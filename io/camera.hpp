#pragma once
#include "io/camera/frame.hpp"
#include <chrono>
#include <memory>
#include <opencv2/core.hpp>
#include <string>
#include <vector>

namespace io {
struct CameraDevice { std::string model, serial; };
struct CameraStatus {
  bool online = false;
  std::string model, serial, error, pixel_format, grab_strategy;
  uint32_t sdk_version = 0;
  int width = 0, height = 0, offset_x = 0, offset_y = 0;
  uint64_t received = 0, overwritten = 0, failures = 0, reconnects = 0;
  double exposure_us = 0;
  bool flip = false;
  std::string timestamp_source = "host_receive";
};
// Sole production backend: Hikrobot USB3 RAW8. Worker exclusively owns the SDK
// handle. readFrame consumes a bounded latest-frame mailbox and can time out.
class Camera {
public:
  explicit Camera(const std::string & config_path, const std::string & camera_sn_override = {});
  ~Camera();
  Camera(const Camera &) = delete;
  Camera & operator=(const Camera &) = delete;
  bool readFrame(CameraFrame &, std::chrono::milliseconds timeout = std::chrono::milliseconds(500));
  void stop();
  CameraStatus status() const;
  std::string serial_number() const;
  static std::vector<CameraDevice> enumerate();
  static uint32_t sdkVersion();
  bool read_raw(cv::Mat &, int &, std::chrono::steady_clock::time_point &);
  void read(cv::Mat &, std::chrono::steady_clock::time_point &);
  // Calibration only; conversion is on the caller, never the RAW worker.
  static cv::Mat toBgr(const CameraFrame &);
private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace io
