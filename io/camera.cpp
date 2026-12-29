#include "camera.hpp"
#include "MvCameraControl.h"
#include <yaml-cpp/yaml.h>
#include <opencv2/imgproc.hpp>
#include <atomic>
#include <condition_variable>
#include <cmath>
#include <cstring>
#include <iostream>
#include <mutex>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <thread>
#include <sys/file.h>
#include <fcntl.h>
#include <unistd.h>

namespace io {
namespace {
std::string sdkError(const char * operation, int result) {
  std::ostringstream text;
  text << operation << " failed: 0x" << std::hex << static_cast<uint32_t>(result);
  return text.str();
}
void require(int result, const char * operation) {
  if (result != MV_OK) throw std::runtime_error(sdkError(operation, result));
}
template <size_t N> std::string sdkString(const unsigned char (&data)[N]) {
  const char * p = reinterpret_cast<const char *>(data);
  return std::string(p, strnlen(p, N));
}
CameraDevice describe(const MV_CC_DEVICE_INFO & device) {
  return {sdkString(device.SpecialInfo.stUsb3VInfo.chModelName),
          sdkString(device.SpecialInfo.stUsb3VInfo.chSerialNumber)};
}
BayerPattern patternOf(MvGvspPixelType format) {
  switch (format) {
    case PixelType_Gvsp_BayerRG8: return BayerPattern::RGGB;
    case PixelType_Gvsp_BayerGB8: return BayerPattern::GBRG;
    case PixelType_Gvsp_BayerGR8: return BayerPattern::GRBG;
    case PixelType_Gvsp_BayerBG8: return BayerPattern::BGGR;
    default: throw std::runtime_error("Camera must provide unpacked Bayer RAW8");
  }
}
}  // namespace

struct Camera::Impl {
  std::string requested_sn;
  int width = 0, height = 0, offset_x = 0, offset_y = 0, reconnect_ms = 1000;
  double exposure_us = 5000, gain = 0, frame_rate = 0;
  bool flip = false;
  std::atomic<bool> quit{false};
  mutable std::mutex mutex;
  std::condition_variable ready;
  std::optional<CameraFrame> latest;
  CameraStatus state;
  std::thread worker;
  int lock_fd = -1;
  ~Impl() {
    quit = true;
    ready.notify_all();
    if (worker.joinable()) worker.join();
    if (lock_fd >= 0) { flock(lock_fd, LOCK_UN); close(lock_fd); }
  }
  void setError(const std::string & message) {
    std::lock_guard<std::mutex> guard(mutex);
    if (state.error != message) std::cerr << "[camera] " << message << '\n';
    state.online = false;
    state.error = message;
    ++state.failures;
    latest.reset();
    ready.notify_all();
  }
  void pause() {
    std::unique_lock<std::mutex> lock(mutex);
    ready.wait_for(lock, std::chrono::milliseconds(reconnect_ms), [&] { return quit.load(); });
  }
  void run() {
    while (!quit) {
      void * handle = nullptr;
      bool opened = false, grabbing = false;
      try {
        MV_CC_DEVICE_INFO_LIST list{};
        require(MV_CC_EnumDevices(MV_USB_DEVICE, &list), "enumerate USB cameras");
        MV_CC_DEVICE_INFO * selected = nullptr;
        unsigned candidates = 0;
        for (unsigned i = 0; i < list.nDeviceNum; ++i) {
          const auto info = describe(*list.pDeviceInfo[i]);
          if (!requested_sn.empty()) {
            if (info.serial == requested_sn) selected = list.pDeviceInfo[i];
          } else if (info.model == "MV-CS016-10UC") {
            selected = list.pDeviceInfo[i]; ++candidates;
          }
        }
        if (requested_sn.empty() && candidates != 1)
          throw std::runtime_error("Expected exactly one MV-CS016-10UC; configure camera.sn explicitly");
        if (!selected) throw std::runtime_error("Requested camera SN is not connected: " + requested_sn);
        const auto info = describe(*selected);
        if (info.model != "MV-CS016-10UC") throw std::runtime_error("Unexpected camera model: " + info.model);
        require(MV_CC_CreateHandle(&handle, selected), "create handle");
        require(MV_CC_OpenDevice(handle), "open camera"); opened = true;
        require(MV_CC_SetEnumValue(handle, "TriggerMode", 0), "disable trigger");
        require(MV_CC_SetEnumValue(handle, "ExposureAuto", 0), "disable auto exposure");
        require(MV_CC_SetEnumValue(handle, "GainAuto", 0), "disable auto gain");
        require(MV_CC_SetFloatValue(handle, "ExposureTime", exposure_us), "set exposure");
        require(MV_CC_SetFloatValue(handle, "Gain", gain), "set gain");
        require(MV_CC_SetIntValue(handle, "OffsetX", 0), "reset OffsetX");
        require(MV_CC_SetIntValue(handle, "OffsetY", 0), "reset OffsetY");
        if (width) require(MV_CC_SetIntValue(handle, "Width", width), "set Width");
        if (height) require(MV_CC_SetIntValue(handle, "Height", height), "set Height");
        if (offset_x) require(MV_CC_SetIntValue(handle, "OffsetX", offset_x), "set OffsetX");
        if (offset_y) require(MV_CC_SetIntValue(handle, "OffsetY", offset_y), "set OffsetY");
        if (frame_rate > 0) {
          require(MV_CC_SetBoolValue(handle, "AcquisitionFrameRateEnable", true), "enable frame rate");
          require(MV_CC_SetFloatValue(handle, "AcquisitionFrameRate", frame_rate), "set frame rate");
        }
        MVCC_ENUMVALUE pixel{};
        require(MV_CC_GetEnumValue(handle, "PixelFormat", &pixel), "get pixel format");
        std::optional<unsigned> raw_format;
        for (unsigned i = 0; i < pixel.nSupportedNum; ++i) {
          try {
            (void)patternOf(static_cast<MvGvspPixelType>(pixel.nSupportValue[i]));
            raw_format = pixel.nSupportValue[i];
            if (pixel.nSupportValue[i] == pixel.nCurValue) break;
          } catch (const std::exception &) {}
        }
        if (!raw_format) throw std::runtime_error("Camera exposes no supported Bayer RAW8 format");
        require(MV_CC_SetEnumValue(handle, "PixelFormat", *raw_format), "select RAW8");
        // This SDK release has no portable Linux SetGrabStrategy API. A single
        // SDK node is continuously drained by this worker into the latest-only
        // application mailbox, bounding SDK backlog without a Windows-only call.
        require(MV_CC_SetImageNodeNum(handle, 1), "set bounded SDK buffers");
        require(MV_CC_StartGrabbing(handle), "start grabbing"); grabbing = true;
        {
          std::lock_guard<std::mutex> guard(mutex);
          state.model = info.model; state.serial = info.serial;
          state.grab_strategy = "single_sdk_node_latest_application_mailbox";
          state.error.clear(); state.flip = flip; ++state.reconnects;
        }
        auto last_frame = std::chrono::steady_clock::now();
        while (!quit) {
          MV_FRAME_OUT raw{};
          const int result = MV_CC_GetImageBuffer(handle, &raw, 100);
          if (result == MV_E_NODATA) {
            if (std::chrono::steady_clock::now() - last_frame > std::chrono::seconds(2))
              throw std::runtime_error("No camera frames for 2 seconds; reopening device");
            continue;
          }
          require(result, "get RAW image");
          // Every acquired SDK buffer is released exactly once, including error paths.
          struct Release { void * handle; MV_FRAME_OUT * frame;
            ~Release() { if (frame) MV_CC_FreeImageBuffer(handle, frame); } } release{handle, &raw};
          CameraFrame frame;
          frame.timestamp = std::chrono::steady_clock::now();
          const auto & meta = raw.stFrameInfo;
          const int w = meta.nWidth, h = meta.nHeight;
          if (w <= 0 || h <= 0 || (w & 1) || (h & 1) || !raw.pBufAddr ||
              meta.nFrameLen != static_cast<size_t>(w) * h)
            throw std::runtime_error("Unsupported RAW8 geometry/stride/chunk payload");
          // MVS pixel type describes the delivered CFA origin. Do not apply ROI
          // offsets again and accidentally shift an already-corrected pattern.
          frame.bayer = patternOf(meta.enPixelType);
          frame.raw8 = cv::Mat(h, w, CV_8UC1, raw.pBufAddr, static_cast<size_t>(w)).clone();
          frame.frame_id = meta.nFrameNum;
          frame.device_ticks = (uint64_t(meta.nDevTimeStampHigh) << 32) | meta.nDevTimeStampLow;
          frame.sdk_host_timestamp = meta.nHostTimeStamp;
          frame.exposure_us = meta.fExposureTime > 0 ? meta.fExposureTime : exposure_us;
          frame.offset_x = meta.nOffsetX; frame.offset_y = meta.nOffsetY;
          frame.camera_sn = info.serial;
          if (flip) {
            // Scalar rotation cannot race with the process-wide OpenCV TBB pool.
            for (size_t a = 0, b = frame.raw8.total() - 1; a < b; ++a, --b)
              std::swap(frame.raw8.data[a], frame.raw8.data[b]);
            frame.bayer = bayerAtOffset(frame.bayer, w - 1, h - 1);
          }
          const int released = MV_CC_FreeImageBuffer(handle, &raw);
          release.frame = nullptr;
          require(released, "release RAW image buffer");
          last_frame = frame.timestamp;
          {
            std::lock_guard<std::mutex> guard(mutex);
            if (latest) ++state.overwritten;
            state.width = w; state.height = h;
            state.offset_x = frame.offset_x; state.offset_y = frame.offset_y;
            state.pixel_format = std::string("Bayer") + bayerName(frame.bayer) + "8";
            state.exposure_us = frame.exposure_us; state.online = true; ++state.received;
            latest = std::move(frame);
          }
          ready.notify_all();
        }
      } catch (const std::exception & error) { setError(error.what()); }
      if (grabbing) MV_CC_StopGrabbing(handle);
      if (opened) MV_CC_CloseDevice(handle);
      if (handle) MV_CC_DestroyHandle(handle);
      { std::lock_guard<std::mutex> guard(mutex); state.online = false; }
      if (!quit) pause();
    }
    ready.notify_all();
  }
};

Camera::Camera(const std::string & config_path, const std::string & override_sn)
: impl_(std::make_unique<Impl>()) {
  const auto cfg = YAML::LoadFile(config_path)["camera"];
  if (!cfg || !cfg.IsMap()) throw std::invalid_argument("Missing camera configuration map");
  auto & p = *impl_;
  if (cfg["sn"]) p.requested_sn = cfg["sn"].as<std::string>();
  if (!override_sn.empty()) p.requested_sn = override_sn;
  if (cfg["width"]) p.width = cfg["width"].as<int>();
  if (cfg["height"]) p.height = cfg["height"].as<int>();
  if (cfg["offset_x"]) p.offset_x = cfg["offset_x"].as<int>();
  if (cfg["offset_y"]) p.offset_y = cfg["offset_y"].as<int>();
  if (cfg["exposure_us"]) p.exposure_us = cfg["exposure_us"].as<double>();
  if (cfg["gain"]) p.gain = cfg["gain"].as<double>();
  if (cfg["frame_rate"]) p.frame_rate = cfg["frame_rate"].as<double>();
  if (cfg["flip"]) p.flip = cfg["flip"].as<bool>();
  if (cfg["reconnect_ms"]) p.reconnect_ms = cfg["reconnect_ms"].as<int>();
  if (p.width < 0 || p.height < 0 || (p.width & 1) || (p.height & 1) ||
      p.offset_x < 0 || p.offset_y < 0 || !std::isfinite(p.exposure_us) || !std::isfinite(p.gain) ||
      !std::isfinite(p.frame_rate) || p.exposure_us <= 0 || p.gain < 0 ||
      p.frame_rate < 0 || p.reconnect_ms < 100)
    throw std::invalid_argument("Invalid camera geometry, exposure, gain or reconnect interval");
  p.state.sdk_version = sdkVersion();
  // Shared by main and calibration; MVS exclusive-open is a second guard.
  p.lock_fd = open("/tmp/sp-vision-hikrobot.lock", O_CREAT | O_CLOEXEC | O_RDWR, 0600);
  if (p.lock_fd < 0 || flock(p.lock_fd, LOCK_EX | LOCK_NB) != 0)
    throw std::runtime_error("Camera is already owned by another vision/calibration process");
  p.worker = std::thread([&p] { p.run(); });
}
Camera::~Camera() = default;
void Camera::stop() {
  impl_->quit = true; impl_->ready.notify_all();
  if (impl_->worker.joinable()) impl_->worker.join();
}
bool Camera::readFrame(CameraFrame & frame, std::chrono::milliseconds timeout) {
  frame = {};
  std::unique_lock<std::mutex> lock(impl_->mutex);
  impl_->ready.wait_for(lock, timeout, [&] { return impl_->quit.load() || impl_->latest.has_value(); });
  if (impl_->quit || !impl_->latest) return false;
  frame = std::move(*impl_->latest); impl_->latest.reset(); return true;
}
CameraStatus Camera::status() const {
  std::lock_guard<std::mutex> guard(impl_->mutex); return impl_->state;
}
std::string Camera::serial_number() const { return status().serial; }
uint32_t Camera::sdkVersion() { return MV_CC_GetSDKVersion(); }
std::vector<CameraDevice> Camera::enumerate() {
  MV_CC_DEVICE_INFO_LIST devices{};
  require(MV_CC_EnumDevices(MV_USB_DEVICE, &devices), "enumerate USB cameras");
  std::vector<CameraDevice> result;
  for (unsigned i = 0; i < devices.nDeviceNum; ++i) result.push_back(describe(*devices.pDeviceInfo[i]));
  return result;
}
bool Camera::read_raw(cv::Mat & raw, int & layout, std::chrono::steady_clock::time_point & timestamp) {
  CameraFrame frame;
  if (!readFrame(frame)) { raw.release(); timestamp = {}; return false; }
  raw = frame.raw8; layout = static_cast<int>(frame.bayer); timestamp = frame.timestamp; return true;
}
cv::Mat Camera::toBgr(const CameraFrame & frame) {
  return cameraFrameToBgr(frame);
}
void Camera::read(cv::Mat & bgr, std::chrono::steady_clock::time_point & timestamp) {
  CameraFrame frame;
  if (!readFrame(frame)) throw std::runtime_error("Camera read timed out: " + status().error);
  bgr = toBgr(frame); timestamp = frame.timestamp;
}
}  // namespace io
