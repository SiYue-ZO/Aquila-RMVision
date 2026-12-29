#ifndef BPU_NMS_HPP
#define BPU_NMS_HPP
#include <opencv2/core.hpp>
#include <algorithm>
#include <cmath>
#include <numeric>
#include <stdexcept>
#include <vector>
namespace bpu
{
/// Class-agnostic greedy NMS, matching the former OpenCV DNN NMSBoxes contract.
inline void nmsBoxes(const std::vector<cv::Rect> & boxes, const std::vector<float> & scores,
                     float score_threshold, float iou_threshold, std::vector<int> & keep)
{
  if (boxes.size() != scores.size()) throw std::invalid_argument("NMS size mismatch");
  keep.clear();
  std::vector<int> order;
  for (std::size_t i = 0; i < boxes.size(); ++i)
    if (std::isfinite(scores[i]) && scores[i] > score_threshold && boxes[i].area() > 0)
      order.push_back(static_cast<int>(i));
  std::stable_sort(order.begin(), order.end(), [&](int a, int b) { return scores[a] > scores[b]; });
  for (int index : order) {
    bool accept = true;
    for (int chosen : keep) {
      const double inter = static_cast<double>((boxes[index] & boxes[chosen]).area());
      const double area = static_cast<double>(boxes[index].area()) + boxes[chosen].area() - inter;
      if (area > 0 && inter / area > iou_threshold) { accept = false; break; }
    }
    if (accept) keep.push_back(index);
  }
}
}
#endif
