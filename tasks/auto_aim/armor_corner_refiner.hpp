#ifndef AUTO_AIM__ARMOR_CORNER_REFINER_HPP
#define AUTO_AIM__ARMOR_CORNER_REFINER_HPP

#include <opencv2/core.hpp>
#include <string>

#include "armor.hpp"

namespace auto_aim
{

struct CornerRefineResult
{
  bool success = false;
  double mean_shift_px = 0.0;

  // 性能剖析用子计时（ms；不参与判定，调用方可忽略）。用于回答"一次尝试的钱花在哪"：
  //   threshold_ms = 二值化（gray 输入时含来源转换前的那一步）
  //   contours_ms  = findContours
  //   minarea_ms   = 逐轮廓 minAreaRect + Lightbar 构造
  double threshold_ms = 0.0;
  double contours_ms = 0.0;
  double minarea_ms = 0.0;
};

/// Refines network-provided armor corners by matching the two bright light bars in a local BGR ROI.
/// A failed refinement never changes Armor::points.
class ArmorCornerRefiner
{
public:
  explicit ArmorCornerRefiner(const std::string & config_path);

  /// Expanded source-image ROI required by refine(). The result is clipped to image_size.
  cv::Rect sourceRoi(const Armor & armor, const cv::Size & image_size) const;

  /// 与请求 ROI 求交 + 偶对齐（NV12 / Y 平面取图的统一口径；宽高 <8 视为无效）。
  /// 供探测器、Web 面板与基准共用同一份口径，避免各处各写一份而对拍不上。
  static cv::Rect alignedRoi(const cv::Rect & requested, const cv::Size & image_size);

  /// Build the exact threshold image consumed by the contour matcher. Intended for Web/debug
  /// rendering as well as keeping the production and diagnostic preprocessing identical.
  cv::Mat binaryImage(const cv::Mat & bgr_roi) const;

  /// 灰度输入版本（只做二值化）。生产 NV12 路径现在直接喂 Y 平面 ROI（零拷贝、零彩色转换），
  /// Web 的 "corner binary" 面板也用它，保证面板与生产的二值图逐位一致。
  cv::Mat binaryImageGray(const cv::Mat & gray_roi) const;

  /// Web 调试线程专用的串行版本。它们保持与上述接口相同的阈值语义，但不调用 imgproc，
  /// 因而可与主循环的 cv::setNumThreads(4/1) 并发执行。
  cv::Mat binaryImageSerial(const cv::Mat & bgr_roi) const;
  cv::Mat binaryImageGraySerial(const cv::Mat & gray_roi) const;

  /// Convenience entry point for callers that already have a complete BGR frame.
  CornerRefineResult refine(Armor & armor, const cv::Mat & bgr_img) const;

  /// ROI entry point used by RDK to avoid converting a complete NV12 frame to BGR.
  /// roi_origin is the top-left corner of bgr_roi in the source-image coordinate system.
  CornerRefineResult refine(
    Armor & armor, const cv::Mat & bgr_roi, const cv::Point2f & roi_origin) const;

  /// Grayscale ROI entry point used by the RAW8 RDK path.
  CornerRefineResult refineGray(
    Armor & armor, const cv::Mat & gray_roi, const cv::Point2f & roi_origin) const;

private:
  bool checkLightbar(const Lightbar & lightbar) const;
  CornerRefineResult refineBinary(
    Armor & armor, cv::Mat binary, const cv::Point2f & roi_origin) const;

  double threshold_ = 150.0;
  double roi_height_scale_ = 1.5;  // 总高倍率（yaml traditional_roi_height_scale）
  double roi_width_scale_ = 1.5;   // 总宽倍率（yaml traditional_roi_width_scale，缺省同旧硬编码值）
  double max_angle_error_ = CV_PI / 4;
  double min_lightbar_ratio_ = 1.5;
  double max_lightbar_ratio_ = 20.0;
  double min_lightbar_length_ = 8.0;
};

}  // namespace auto_aim

#endif  // AUTO_AIM__ARMOR_CORNER_REFINER_HPP
