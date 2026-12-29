#pragma once
#include <chrono>
#include <cstdint>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <stdexcept>
#include <string>

namespace io {
// Vendor-independent vocabulary. Never cast an MVS pixel-format value to it.
enum class BayerPattern : int { RGGB = 1, GBRG = 2, GRBG = 3, BGGR = 4 };
inline const char * bayerName(BayerPattern p) {
  switch (p) {
    case BayerPattern::RGGB: return "RGGB";
    case BayerPattern::GBRG: return "GBRG";
    case BayerPattern::GRBG: return "GRBG";
    case BayerPattern::BGGR: return "BGGR";
  }
  throw std::invalid_argument("Invalid Bayer pattern");
}
inline BayerPattern bayerAtOffset(BayerPattern p, int x, int y) {
  if (x & 1) switch (p) {
    case BayerPattern::RGGB: p = BayerPattern::GRBG; break;
    case BayerPattern::GRBG: p = BayerPattern::RGGB; break;
    case BayerPattern::GBRG: p = BayerPattern::BGGR; break;
    case BayerPattern::BGGR: p = BayerPattern::GBRG; break;
  }
  if (y & 1) switch (p) {
    case BayerPattern::RGGB: p = BayerPattern::GBRG; break;
    case BayerPattern::GBRG: p = BayerPattern::RGGB; break;
    case BayerPattern::GRBG: p = BayerPattern::BGGR; break;
    case BayerPattern::BGGR: p = BayerPattern::GRBG; break;
  }
  return p;
}
struct CameraFrame {
  cv::Mat raw8;  // Application-owned; remains valid after SDK buffer release.
  BayerPattern bayer = BayerPattern::RGGB;
  uint64_t frame_id = 0;
  std::chrono::steady_clock::time_point timestamp{};
  uint64_t device_ticks = 0;  // Unmapped, never a steady_clock timestamp.
  int64_t sdk_host_timestamp = 0;
  double exposure_us = 0;
  int offset_x = 0, offset_y = 0;
  std::string timestamp_source = "host_receive";
  std::string camera_sn;
};
inline cv::Mat cameraFrameToBgr(const CameraFrame & frame) {
  int code;
  switch (frame.bayer) {
    // OpenCV 4.5 lacks the four-letter aliases. Its historic two-letter
    // names refer to the second image row, so RGGB maps to BayerBG2BGR.
    case BayerPattern::RGGB: code = cv::COLOR_BayerBG2BGR; break;
    case BayerPattern::GBRG: code = cv::COLOR_BayerGR2BGR; break;
    case BayerPattern::GRBG: code = cv::COLOR_BayerGB2BGR; break;
    case BayerPattern::BGGR: code = cv::COLOR_BayerRG2BGR; break;
    default: throw std::invalid_argument("Invalid Bayer layout");
  }
  if (frame.raw8.empty() || frame.raw8.type() != CV_8UC1)
    throw std::invalid_argument("Expected a nonempty RAW8 image");
  cv::Mat bgr;
  cv::cvtColor(frame.raw8, bgr, code);
  return bgr;
}
}  // namespace io
