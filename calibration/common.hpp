#pragma once
#include <yaml-cpp/yaml.h>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>

namespace calibration {
struct Board {
  std::string type;
  cv::Size size;
  double spacing_mm;
  int frames = 30;
  double interval_s = 1.5, min_motion_px = 40;
  explicit Board(const std::string & file) {
    const auto doc = YAML::LoadFile(file);
    type = doc["pattern_type"].as<std::string>();
    size = {doc["pattern_cols"].as<int>(), doc["pattern_rows"].as<int>()};
    spacing_mm = doc["center_distance_mm"].as<double>();
    if (doc["frames"]) frames = doc["frames"].as<int>();
    if (doc["interval_s"]) interval_s = doc["interval_s"].as<double>();
    if (doc["min_motion_px"]) min_motion_px = doc["min_motion_px"].as<double>();
    if ((type != "chessboard" && type != "circles") || size.width < 3 || size.height < 3 ||
        !std::isfinite(spacing_mm) || spacing_mm <= 0)
      throw std::invalid_argument("Invalid calibration board definition");
    if (frames < 6 || !std::isfinite(interval_s) || interval_s < 0.1 ||
        !std::isfinite(min_motion_px) || min_motion_px <= 0)
      throw std::invalid_argument("Invalid calibration capture count, interval or motion threshold");
  }
  std::vector<cv::Point3f> points() const {
    std::vector<cv::Point3f> points;
    for (int row = 0; row < size.height; ++row)
      for (int col = 0; col < size.width; ++col)
        points.emplace_back(col * spacing_mm, row * spacing_mm, 0);
    return points;
  }
  bool detect(const cv::Mat & image, std::vector<cv::Point2f> & corners) const {
    if (type == "circles")
      return cv::findCirclesGrid(image, size, corners, cv::CALIB_CB_SYMMETRIC_GRID);
    cv::Mat gray;
    if (image.channels() == 1) gray = image;
    else cv::cvtColor(image, gray, cv::COLOR_BGR2GRAY);
    if (cv::findChessboardCornersSB(gray, size, corners, cv::CALIB_CB_EXHAUSTIVE)) return true;
    if (!cv::findChessboardCorners(gray, size, corners,
        cv::CALIB_CB_ADAPTIVE_THRESH | cv::CALIB_CB_NORMALIZE_IMAGE)) return false;
    cv::cornerSubPix(gray, corners, {11, 11}, {-1, -1},
        {cv::TermCriteria::COUNT | cv::TermCriteria::EPS, 30, 0.01});
    return true;
  }
};

inline std::vector<std::filesystem::path> images(const std::string & directory) {
  std::map<int, std::filesystem::path> ordered;
  for (const auto & entry : std::filesystem::directory_iterator(directory)) {
    const auto path = entry.path();
    if (!entry.is_regular_file() || (path.extension() != ".jpg" && path.extension() != ".png")) continue;
    const std::string stem = path.stem().string();
    if (stem.empty() || !std::all_of(stem.begin(), stem.end(), [](unsigned char c) { return c >= '0' && c <= '9'; })) continue;
    const int index = std::stoi(stem);
    if (index < 1 || !ordered.emplace(index, path).second)
      throw std::runtime_error("Duplicate/invalid numbered calibration image");
  }
  std::vector<std::filesystem::path> result;
  for (const auto & [index, path] : ordered) {
    if (index != static_cast<int>(result.size() + 1))
      throw std::runtime_error("Calibration image numbers must be continuous from 1");
    result.push_back(path);
  }
  if (result.empty()) throw std::runtime_error("No numbered calibration images");
  return result;
}

inline void checkGeometry(const YAML::Node & runtime, const cv::Size size) {
  const auto camera = runtime["camera"];
  if (!camera) throw std::invalid_argument("Missing runtime camera configuration");
  const int width = camera["width"] ? camera["width"].as<int>() : 0;
  const int height = camera["height"] ? camera["height"].as<int>() : 0;
  if ((width && width != size.width) || (height && height != size.height))
    throw std::runtime_error("Image geometry does not match the runtime camera configuration");
}

inline YAML::Node checkCapture(const YAML::Node & runtime, const std::string & directory,
                              const std::string & board_file) {
  const auto metadata = std::filesystem::path(directory) / "camera.yaml";
  if (!std::filesystem::exists(metadata))
    throw std::runtime_error("Missing camera.yaml capture metadata; cannot verify calibration identity");
  const auto saved = YAML::LoadFile(metadata.string());
  const auto current = runtime["camera"];
  const auto old = saved["camera"];
  const auto board = YAML::LoadFile(board_file);
  if (saved["board"]["pattern_type"].as<std::string>() != board["pattern_type"].as<std::string>() ||
      saved["board"]["pattern_cols"].as<int>() != board["pattern_cols"].as<int>() ||
      saved["board"]["pattern_rows"].as<int>() != board["pattern_rows"].as<int>() ||
      saved["board"]["center_distance_mm"].as<double>() != board["center_distance_mm"].as<double>())
    throw std::runtime_error("Capture/calibration board mismatch");
  for (const std::string key : {"width", "height", "offset_x", "offset_y", "flip"}) {
    if (YAML::Dump(current[key]) != YAML::Dump(old[key]))
      throw std::runtime_error("Capture/runtime camera mismatch: " + key);
  }
  const auto sn = current["sn"] ? current["sn"].as<std::string>() : "";
  const auto actual_sn = saved["actual_sn"].as<std::string>();
  if (actual_sn.empty() || (!sn.empty() && sn != actual_sn))
    throw std::runtime_error("Capture/runtime camera SN mismatch");
  const int width = saved["width"].as<int>(), height = saved["height"].as<int>();
  if (width <= 0 || height <= 0 || (width & 1) || (height & 1))
    throw std::runtime_error("Invalid actual capture geometry");
  checkGeometry(runtime, {width, height});
  const auto bayer = saved["bayer"].as<std::string>();
  if (bayer != "RGGB" && bayer != "GBRG" && bayer != "GRBG" && bayer != "BGGR")
    throw std::runtime_error("Invalid actual capture CFA");
  for (const std::string key : {"offset_x", "offset_y"}) {
    const int requested = current[key] ? current[key].as<int>() : 0;
    if (saved[key].as<int>() < 0 || saved[key].as<int>() != requested)
      throw std::runtime_error("Actual capture ROI mismatch: " + key);
  }
  const bool requested_flip = current["flip"] ? current["flip"].as<bool>() : false;
  if (saved["flip"].as<bool>() != requested_flip)
    throw std::runtime_error("Actual capture flip mismatch");
  return saved;
}

inline void checkImageGeometry(const YAML::Node & capture, const cv::Size size) {
  if (capture["width"].as<int>() != size.width || capture["height"].as<int>() != size.height)
    throw std::runtime_error("Image dimensions differ from actual capture metadata");
}

inline std::vector<double> vectorOf(const YAML::Node & doc, const std::string & key, size_t count) {
  const auto values = doc[key].as<std::vector<double>>();
  if (values.size() != count || !std::all_of(values.begin(), values.end(), [](double v) { return std::isfinite(v); }))
    throw std::runtime_error("Invalid finite calibration vector: " + key);
  return values;
}

inline std::vector<double> values(const cv::Mat & matrix) {
  cv::Mat contiguous = matrix.isContinuous() ? matrix : matrix.clone();
  return {contiguous.ptr<double>(), contiguous.ptr<double>() + contiguous.total()};
}

inline void checkIntrinsics(const YAML::Node & runtime, const YAML::Node & capture) {
  const auto cal = runtime["calibration"];
  if (!cal || !cal["intrinsics_validated"] || !cal["intrinsics_validated"].as<bool>())
    throw std::runtime_error("Intrinsics need independent validation before handeye; calibration.intrinsics_validated is false");
  if (cal["camera_sn"].as<std::string>() != capture["actual_sn"].as<std::string>() ||
      cal["width"].as<int>() != capture["width"].as<int>() ||
      cal["height"].as<int>() != capture["height"].as<int>() ||
      cal["bayer"].as<std::string>() != capture["bayer"].as<std::string>() ||
      cal["flip"].as<bool>() != capture["flip"].as<bool>() ||
      cal["offset_x"].as<int>() != capture["offset_x"].as<int>() ||
      cal["offset_y"].as<int>() != capture["offset_y"].as<int>())
    throw std::runtime_error("Validated intrinsics do not match the capture identity/geometry");
  const auto k = vectorOf(runtime, "camera_matrix", 9);
  (void)vectorOf(runtime, "distort_coeffs", 5);
  const int width = capture["width"].as<int>(), height = capture["height"].as<int>();
  if (k[0] < width * 0.1 || k[4] < height * 0.1 || k[2] <= 0 || k[2] >= width ||
      k[5] <= 0 || k[5] >= height || std::abs(k[1]) > 1e-9 || std::abs(k[3]) > 1e-9 ||
      std::abs(k[6]) > 1e-9 || std::abs(k[7]) > 1e-9 || std::abs(k[8]-1) > 1e-9)
    throw std::runtime_error("Invalid calibrated camera matrix (placeholder or incompatible geometry)");
}
}  // namespace calibration
