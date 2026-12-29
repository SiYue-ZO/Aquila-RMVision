#include "armor_corner_refiner.hpp"

#include "tools/web_image_serial.hpp"

#include <opencv2/imgproc.hpp>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <limits>
#include <vector>

namespace auto_aim
{
namespace
{

bool finitePoint(const cv::Point2f & point)
{
  return std::isfinite(point.x) && std::isfinite(point.y);
}

bool inside(const cv::Point2f & point, const cv::Mat & image)
{
  return point.x >= 0.0F && point.y >= 0.0F && point.x < image.cols && point.y < image.rows;
}

}  // namespace

ArmorCornerRefiner::ArmorCornerRefiner(const std::string & config_path)
{
  const auto yaml = YAML::LoadFile(config_path);
  if (yaml["threshold"]) threshold_ = yaml["threshold"].as<double>();
  if (yaml["traditional_roi_height_scale"])
    roi_height_scale_ = std::clamp(
      yaml["traditional_roi_height_scale"].as<double>(), 1.0, 4.0);
  if (yaml["traditional_roi_width_scale"])  // 总宽倍率（代码里用的端点半宽 = 该值/2）
    roi_width_scale_ = std::clamp(yaml["traditional_roi_width_scale"].as<double>(), 1.0, 4.0);
  if (yaml["max_angle_error"])
    max_angle_error_ = yaml["max_angle_error"].as<double>() / 57.3;
  if (yaml["min_lightbar_ratio"])
    min_lightbar_ratio_ = yaml["min_lightbar_ratio"].as<double>();
  if (yaml["max_lightbar_ratio"])
    max_lightbar_ratio_ = yaml["max_lightbar_ratio"].as<double>();
  if (yaml["min_lightbar_length"])
    min_lightbar_length_ = yaml["min_lightbar_length"].as<double>();
}

cv::Rect ArmorCornerRefiner::alignedRoi(const cv::Rect & requested, const cv::Size & image_size)
{
  cv::Rect r = requested & cv::Rect(0, 0, image_size.width, image_size.height);
  r.x -= r.x % 2;
  r.y -= r.y % 2;
  r.width -= r.width % 2;
  r.height -= r.height % 2;
  if (r.width < 8 || r.height < 8) return {};
  return r;
}

cv::Rect ArmorCornerRefiner::sourceRoi(
  const Armor & armor, const cv::Size & image_size) const
{
  if (armor.points.size() != 4 || image_size.width <= 0 || image_size.height <= 0) return {};
  for (const auto & point : armor.points)
    if (!finitePoint(point)) return {};

  const auto & tl = armor.points[0];
  const auto & tr = armor.points[1];
  const auto & br = armor.points[2];
  const auto & bl = armor.points[3];
  const auto left = bl - tl;
  const auto right = br - tr;
  // The later midpoint construction contributes another half armor height, hence an endpoint
  // extension of (scale - 0.5) produces the requested total vertical ROI scale.
  const float vertical_extension = static_cast<float>(roi_height_scale_ - 0.5);
  const auto tl1 = (tl + bl) / 2 - vertical_extension * left;
  const auto bl1 = (tl + bl) / 2 + vertical_extension * left;
  const auto br1 = (tr + br) / 2 + vertical_extension * right;
  const auto tr1 = (tr + br) / 2 - vertical_extension * right;
  const auto top = tr1 - tl1;
  const auto bottom = br1 - bl1;
  const std::vector<cv::Point2f> expanded = {
    (tl1 + tr) / 2 - static_cast<float>(0.5 * roi_width_scale_) * top,
    (tl1 + tr) / 2 + static_cast<float>(0.5 * roi_width_scale_) * top,
    (bl1 + br) / 2 + static_cast<float>(0.5 * roi_width_scale_) * bottom,
    (bl1 + br) / 2 - static_cast<float>(0.5 * roi_width_scale_) * bottom};

  return cv::boundingRect(expanded) & cv::Rect(0, 0, image_size.width, image_size.height);
}

CornerRefineResult ArmorCornerRefiner::refine(Armor & armor, const cv::Mat & bgr_img) const
{
  const cv::Rect roi = sourceRoi(armor, bgr_img.size());
  if (roi.width <= 0 || roi.height <= 0) return {};
  return refine(armor, bgr_img(roi), cv::Point2f(roi.x, roi.y));
}

CornerRefineResult ArmorCornerRefiner::refine(
  Armor & armor, const cv::Mat & bgr_roi, const cv::Point2f & roi_origin) const
{
  return refineBinary(armor, binaryImage(bgr_roi), roi_origin);
}

CornerRefineResult ArmorCornerRefiner::refineGray(
  Armor & armor, const cv::Mat & gray_roi, const cv::Point2f & roi_origin) const
{
  if (gray_roi.empty() || gray_roi.type() != CV_8UC1) return {};
  const auto t_thr0 = std::chrono::steady_clock::now();
  cv::Mat binary = binaryImageGray(gray_roi);
  const double thr_ms = std::chrono::duration<double, std::milli>(
                          std::chrono::steady_clock::now() - t_thr0)
                          .count();
  CornerRefineResult result = refineBinary(armor, std::move(binary), roi_origin);
  result.threshold_ms = thr_ms;
  return result;
}

CornerRefineResult ArmorCornerRefiner::refineBinary(
  Armor & armor, cv::Mat binary, const cv::Point2f & roi_origin) const
{
  if (armor.points.size() != 4 || binary.empty() || !finitePoint(roi_origin)) return {};

  std::array<cv::Point2f, 4> original;
  std::array<cv::Point2f, 4> local;
  for (size_t i = 0; i < original.size(); ++i) {
    original[i] = armor.points[i];
    if (!finitePoint(original[i])) return {};
    local[i] = original[i] - roi_origin;
  }

  const auto t_cont0 = std::chrono::steady_clock::now();
  std::vector<std::vector<cv::Point>> contours;
  // CHAIN_APPROX_SIMPLE：只保留水平/垂直/对角段的端点，轮廓点数大幅下降 ⇒ minAreaRect
  // 的输入变小。几何结果与 NONE 差 <0.5 px（由 tests/armor_corner_refiner_test 的对拍组守）。
  cv::findContours(binary, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
  const double contours_ms = std::chrono::duration<double, std::milli>(
                               std::chrono::steady_clock::now() - t_cont0)
                               .count();
  const auto t_rect0 = std::chrono::steady_clock::now();
  std::vector<Lightbar> lightbars;
  lightbars.reserve(contours.size());
  for (const auto & contour : contours) {
    if (contour.size() < 3) continue;
    Lightbar lightbar(cv::minAreaRect(contour), lightbars.size());
    if (checkLightbar(lightbar)) lightbars.push_back(std::move(lightbar));
  }
  const double minarea_ms = std::chrono::duration<double, std::milli>(
                              std::chrono::steady_clock::now() - t_rect0)
                              .count();
  if (lightbars.size() < 2) {
    CornerRefineResult fail;
    fail.contours_ms = contours_ms;
    fail.minarea_ms = minarea_ms;
    return fail;
  }

  std::sort(
    lightbars.begin(), lightbars.end(),
    [](const Lightbar & lhs, const Lightbar & rhs) { return lhs.center.x < rhs.center.x; });

  const Lightbar * closest_left = nullptr;
  const Lightbar * closest_right = nullptr;
  float left_distance = std::numeric_limits<float>::max();
  float right_distance = std::numeric_limits<float>::max();
  for (const auto & lightbar : lightbars) {
    const float candidate_left =
      cv::norm(local[0] - lightbar.top) + cv::norm(local[3] - lightbar.bottom);
    if (candidate_left < left_distance) {
      left_distance = candidate_left;
      closest_left = &lightbar;
    }
    const float candidate_right =
      cv::norm(local[2] - lightbar.bottom) + cv::norm(local[1] - lightbar.top);
    if (candidate_right < right_distance) {
      right_distance = candidate_right;
      closest_right = &lightbar;
    }
  }

  // The legacy 15 px limit was tuned at a smaller image scale. RDK restores model points to the
  // 1280x1024 camera domain, so use the same tolerance proportionally to the observed armor height.
  const float armor_height =
    0.5F * (cv::norm(local[3] - local[0]) + cv::norm(local[2] - local[1]));
  const float max_pair_distance = std::max(15.0F, 0.6F * armor_height);
  if (
    closest_left == nullptr || closest_right == nullptr || closest_left == closest_right ||
    closest_left->center.x >= closest_right->center.x ||
    left_distance + right_distance >= max_pair_distance) {
    CornerRefineResult fail;
    fail.contours_ms = contours_ms;
    fail.minarea_ms = minarea_ms;
    return fail;
  }

  const std::array<cv::Point2f, 4> refined_local = {
    closest_left->top, closest_right->top, closest_right->bottom, closest_left->bottom};
  std::array<cv::Point2f, 4> refined;
  double shift_sum = 0.0;
  for (size_t i = 0; i < refined.size(); ++i) {
    if (!finitePoint(refined_local[i]) || !inside(refined_local[i], binary)) {
      CornerRefineResult fail;
      fail.contours_ms = contours_ms;
      fail.minarea_ms = minarea_ms;
      return fail;
    }
    refined[i] = refined_local[i] + roi_origin;
    if (!finitePoint(refined[i])) return {};
    shift_sum += cv::norm(refined[i] - original[i]);
  }

  // Commit only after every validation has succeeded.
  armor.points.assign(refined.begin(), refined.end());
  CornerRefineResult ok;
  ok.success = true;
  ok.mean_shift_px = shift_sum / refined.size();
  ok.contours_ms = contours_ms;
  ok.minarea_ms = minarea_ms;
  return ok;
}

cv::Mat ArmorCornerRefiner::binaryImage(const cv::Mat & bgr_roi) const
{
  if (bgr_roi.empty() || bgr_roi.type() != CV_8UC3) return {};
  cv::Mat gray;
  cv::cvtColor(bgr_roi, gray, cv::COLOR_BGR2GRAY);
  return binaryImageGray(gray);
}

cv::Mat ArmorCornerRefiner::binaryImageGray(const cv::Mat & gray_roi) const
{
  if (gray_roi.empty() || gray_roi.type() != CV_8UC1) return {};
  cv::Mat binary;
  cv::threshold(gray_roi, binary, threshold_, 255, cv::THRESH_BINARY);
  return binary;
}

cv::Mat ArmorCornerRefiner::binaryImageSerial(const cv::Mat & bgr_roi) const
{
  cv::Mat gray, binary;
  if (!tools::web_image::bgrToGray(bgr_roi, gray) ||
      !tools::web_image::thresholdBinary(gray, threshold_, binary)) {
    return {};
  }
  return binary;
}

cv::Mat ArmorCornerRefiner::binaryImageGraySerial(const cv::Mat & gray_roi) const
{
  cv::Mat binary;
  if (!tools::web_image::thresholdBinary(gray_roi, threshold_, binary)) return {};
  return binary;
}

bool ArmorCornerRefiner::checkLightbar(const Lightbar & lightbar) const
{
  return lightbar.angle_error < max_angle_error_ && lightbar.ratio > min_lightbar_ratio_ &&
         lightbar.ratio < max_lightbar_ratio_ && lightbar.length > min_lightbar_length_;
}

}  // namespace auto_aim
