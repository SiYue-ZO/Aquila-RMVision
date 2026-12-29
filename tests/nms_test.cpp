#include "tasks/bpu/nms.hpp"
#include <cstdlib>
#include <iostream>
#include <limits>
namespace {
void expect(bool ok) { if (!ok) { std::cerr << "NMS mismatch\n"; std::exit(1); } }
}
int main() {
  std::vector<cv::Rect> boxes{{0,0,10,10},{1,1,10,10},{40,40,10,10},{80,80,10,10},{90,90,0,0}};
  std::vector<float> scores{0.9F,0.8F,0.9F,0.5F,1.0F};
  std::vector<int> keep;
  bpu::nmsBoxes(boxes,scores,0.5F,0.3F,keep);
  expect(keep==std::vector<int>({0,2}));
  scores[0]=std::numeric_limits<float>::quiet_NaN();
  bpu::nmsBoxes(boxes,scores,0.5F,0.3F,keep);
  expect(keep==std::vector<int>({2,1}));
  bpu::nmsBoxes({}, {}, 0.5F,0.3F,keep);
  expect(keep.empty());
  std::cout << "PASS: NMS suppression, stable equal scores and invalid candidates\n";
}
