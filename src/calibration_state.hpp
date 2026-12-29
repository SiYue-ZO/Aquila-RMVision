#pragma once
#include <Eigen/Dense>
#include <cmath>
#include <string>
#include <vector>
#include <yaml-cpp/yaml.h>

namespace vision
{
inline std::string calibrationError(const YAML::Node & yaml, const std::string & serial,
                                    int width, int height, const std::string & bayer, bool flip,
                                    int offset_x=0, int offset_y=0)
{
  const auto cal = yaml["calibration"];
  if (!cal || !cal["enabled"] || !cal["enabled"].as<bool>()) return "not_calibrated";
  try {
    if (!cal["intrinsics_validated"] || !cal["intrinsics_validated"].as<bool>())
      return "intrinsics_not_validated";
    if (serial.empty() || cal["camera_sn"].as<std::string>() != serial ||
        cal["width"].as<int>() != width || cal["height"].as<int>() != height ||
        cal["bayer"].as<std::string>() != bayer || cal["flip"].as<bool>() != flip ||
        !cal["offset_x"] || !cal["offset_y"] || cal["offset_x"].as<int>() != offset_x ||
        cal["offset_y"].as<int>() != offset_y)
      return "calibration_geometry_mismatch";
    for (const auto key : {"camera_matrix", "distort_coeffs", "t_camera2gimbal"}) {
      const auto values = yaml[key].as<std::vector<double>>();
      const size_t expected = std::string(key) == "camera_matrix" ? 9 :
        std::string(key) == "distort_coeffs" ? 5 : 3;
      if (values.size() != expected) return "invalid_calibration_shape";
      for (const auto value : values) if (!std::isfinite(value)) return "nonfinite_calibration";
    }
    const auto k = yaml["camera_matrix"].as<std::vector<double>>();
    if (k[0] <= 0 || k[4] <= 0 || k[2] < 0 || k[2] >= width || k[5] < 0 || k[5] >= height ||
        std::abs(k[6]) > 1e-9 || std::abs(k[7]) > 1e-9 || std::abs(k[8] - 1) > 1e-9)
      return "invalid_camera_matrix";
    for (const auto key : {"R_camera2gimbal", "R_gimbal2imubody"}) {
      const auto values = yaml[key].as<std::vector<double>>();
      if (values.size() != 9) return "invalid_rotation_shape";
      const Eigen::Map<const Eigen::Matrix<double,3,3,Eigen::RowMajor>> r(values.data());
      if (!r.allFinite() || (r * r.transpose() - Eigen::Matrix3d::Identity()).norm() > 1e-3 ||
          std::abs(r.determinant() - 1) > 1e-3) return "invalid_rotation";
    }
    return {};
  } catch (const std::exception &) { return "missing_calibration_fields"; }
}
}  // namespace vision
