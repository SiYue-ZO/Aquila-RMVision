#include "components/camera/frame_source.hpp"

#include <MvCameraControl.h>

#include <cstdio>
#include <limits>
#include <stdexcept>
#include <string_view>
#include <utility>

namespace rmvision::components {
namespace {

constexpr unsigned int frame_timeout_ms = 1000;

template<typename FrameInfo>
std::uint64_t frameByteLength(const FrameInfo& info) {
    if constexpr (requires { info.nFrameLenEx; }) {
        if (info.nFrameLenEx != 0) {
            return info.nFrameLenEx;
        }
    }
    return info.nFrameLen;
}

void checkMvs(int status, std::string_view action) {
    if (status != MV_OK) {
        throw std::runtime_error(std::string(action) +
                                 cv::format(" failed (MVS 0x%08X)", static_cast<unsigned int>(status)));
    }
}

void warnMvs(int status, const char* action) noexcept {
    if (status != MV_OK) {
        std::fprintf(stderr, "%s failed (MVS 0x%08X)\n", action, static_cast<unsigned int>(status));
    }
}

class MvsImageBuffer {
public:
    explicit MvsImageBuffer(void* camera) : camera_(camera) {
        const int status = MV_CC_GetImageBuffer(camera_, &frame_, frame_timeout_ms);
        if (static_cast<unsigned int>(status) == MV_E_NODATA) {
            throw std::runtime_error("Hikrobot camera returned no frame within " +
                                     std::to_string(frame_timeout_ms) + " ms. Check the camera connection.");
        }
        checkMvs(status, "MV_CC_GetImageBuffer");
    }

    ~MvsImageBuffer() {
        warnMvs(MV_CC_FreeImageBuffer(camera_, &frame_), "MV_CC_FreeImageBuffer");
    }

    MvsImageBuffer(const MvsImageBuffer&) = delete;
    MvsImageBuffer& operator=(const MvsImageBuffer&) = delete;

    const MV_FRAME_OUT& frame() const { return frame_; }

private:
    void* camera_;
    MV_FRAME_OUT frame_{};
};

class HikrobotFrameSource final : public FrameSource {
public:
    ~HikrobotFrameSource() override {
        if (grabbing_) {
            warnMvs(MV_CC_StopGrabbing(camera_), "MV_CC_StopGrabbing");
        }
        if (open_) {
            if (previous_acquisition_mode_) {
                warnMvs(MV_CC_SetEnumValue(camera_, "AcquisitionMode", *previous_acquisition_mode_),
                        "Restore AcquisitionMode");
            }
            if (previous_trigger_mode_) {
                warnMvs(MV_CC_SetEnumValue(camera_, "TriggerMode", *previous_trigger_mode_), "Restore TriggerMode");
            }
            warnMvs(MV_CC_CloseDevice(camera_), "MV_CC_CloseDevice");
        }
        if (camera_) {
            warnMvs(MV_CC_DestroyHandle(camera_), "MV_CC_DestroyHandle");
        }
#ifdef RMVISION_MVS_HAS_SDK_LIFECYCLE
        if (initialized_) {
            warnMvs(MV_CC_Finalize(), "MV_CC_Finalize");
        }
#endif
    }

    void start(int index) {
        if (index < 0) {
            throw std::invalid_argument("Hikrobot camera index must be nonnegative");
        }
#ifdef RMVISION_MVS_HAS_SDK_LIFECYCLE
        checkMvs(MV_CC_Initialize(), "MV_CC_Initialize");
        initialized_ = true;
#endif

        MV_CC_DEVICE_INFO_LIST devices{};
        checkMvs(MV_CC_EnumDevices(MV_USB_DEVICE | MV_GIGE_DEVICE, &devices), "MV_CC_EnumDevices");
        if (devices.nDeviceNum == 0) {
            throw std::runtime_error("No Hikrobot camera found (USB3 Vision or GigE Vision)");
        }
        if (static_cast<unsigned int>(index) >= devices.nDeviceNum || index >= MV_MAX_DEVICE_NUM ||
            !devices.pDeviceInfo[index]) {
            throw std::invalid_argument("Hikrobot camera index " + std::to_string(index) +
                                        " is unavailable (" + std::to_string(devices.nDeviceNum) + " devices found)");
        }
        checkMvs(MV_CC_CreateHandle(&camera_, devices.pDeviceInfo[index]), "MV_CC_CreateHandle");
        checkMvs(MV_CC_OpenDevice(camera_), "MV_CC_OpenDevice");
        open_ = true;

        previous_trigger_mode_ = setPreviewMode("TriggerMode", MV_TRIGGER_MODE_OFF);
        previous_acquisition_mode_ = setPreviewMode("AcquisitionMode", MV_ACQ_MODE_CONTINUOUS);
        const int strategy = MV_CC_SetGrabStrategy(camera_, MV_GrabStrategy_LatestImagesOnly);
        if (static_cast<unsigned int>(strategy) == MV_E_SUPPORT) {
            warnMvs(strategy, "Set latest-frame strategy; using the SDK default strategy");
        } else {
            checkMvs(strategy, "MV_CC_SetGrabStrategy");
        }
        checkMvs(MV_CC_StartGrabbing(camera_), "MV_CC_StartGrabbing");
        grabbing_ = true;
    }

    std::optional<ImageFrame> next() override {
        const MvsImageBuffer buffer(camera_);
        const auto capture_time = std::chrono::steady_clock::now();
        const auto& frame = buffer.frame();
        const auto& info = frame.stFrameInfo;
        const unsigned int width = info.nExtendWidth != 0 ? info.nExtendWidth : info.nWidth;
        const unsigned int height = info.nExtendHeight != 0 ? info.nExtendHeight : info.nHeight;
        const auto source_bytes = frameByteLength(info);
        constexpr auto max_dimension = static_cast<unsigned int>(std::numeric_limits<int>::max());
        constexpr auto max_buffer_bytes = std::numeric_limits<unsigned int>::max();
        if (!frame.pBufAddr || width == 0 || height == 0 || width > max_dimension ||
            height > max_dimension || source_bytes == 0 || source_bytes > max_buffer_bytes) {
            throw std::runtime_error("Hikrobot camera returned an invalid image buffer");
        }
        const auto bgr_bytes = static_cast<std::uint64_t>(width) * height * 3;
        if (bgr_bytes > max_buffer_bytes) {
            throw std::runtime_error("Hikrobot image exceeds the MVS pixel conversion size limit");
        }

        // 像素转换写入应用持有的 BGR 内存，归还 SDK 缓冲后仍可安全检测。
        cv::Mat image(static_cast<int>(height), static_cast<int>(width), CV_8UC3);
        MV_CC_PIXEL_CONVERT_PARAM_EX conversion{};
        conversion.nWidth = width;
        conversion.nHeight = height;
        conversion.enSrcPixelType = info.enPixelType;
        conversion.pSrcData = frame.pBufAddr;
        conversion.nSrcDataLen = static_cast<unsigned int>(source_bytes);
        conversion.enDstPixelType = PixelType_Gvsp_BGR8_Packed;
        conversion.pDstBuffer = image.data;
        conversion.nDstBufferSize = static_cast<unsigned int>(bgr_bytes);
        checkMvs(MV_CC_ConvertPixelTypeEx(camera_, &conversion), "MV_CC_ConvertPixelTypeEx to BGR8");
        if (conversion.nDstLen != bgr_bytes) {
            throw std::runtime_error("Hikrobot returned an incomplete BGR image");
        }
        return ImageFrame{sequence_++, std::move(image), capture_time};
    }

private:
    std::optional<unsigned int> setPreviewMode(const char* feature, unsigned int value) {
        MVCC_ENUMVALUE previous{};
        checkMvs(MV_CC_GetEnumValue(camera_, feature, &previous), std::string("Read ") + feature);
        if (previous.nCurValue == value) {
            return std::nullopt;
        }
        checkMvs(MV_CC_SetEnumValue(camera_, feature, value), std::string("Set ") + feature);
        return previous.nCurValue;
    }

    void* camera_{};
    std::uint64_t sequence_{};
#ifdef RMVISION_MVS_HAS_SDK_LIFECYCLE
    bool initialized_{};
#endif
    bool open_{};
    bool grabbing_{};
    std::optional<unsigned int> previous_trigger_mode_;
    std::optional<unsigned int> previous_acquisition_mode_;
};

}  // namespace

std::unique_ptr<FrameSource> openHikrobotFrameSource(int index) {
    auto source = std::make_unique<HikrobotFrameSource>();
    source->start(index);
    return source;
}

}  // namespace rmvision::components
