#ifndef BPU__BAYER_IMAGE_HPP_
#define BPU__BAYER_IMAGE_HPP_

#include <opencv2/core.hpp>

namespace bpu
{

/// Convert one 2x2 Bayer block into one luma sample and one UV sample per 2x2 output block.
/// Output dimensions are raw.cols/2 by raw.rows/2 and use tightly packed NV12.
cv::Mat bayerToNv12Half(const cv::Mat & raw, int bayer_layout);

/// Even-align and clip a source ROI, then demosaic only that ROI.
cv::Mat bayerRoiToGray(
  const cv::Mat & raw, const cv::Rect & requested, int bayer_layout, cv::Rect & actual);
cv::Mat bayerRoiToBgr(
  const cv::Mat & raw, const cv::Rect & requested, int bayer_layout, cv::Rect & actual);

}  // namespace bpu

#endif
