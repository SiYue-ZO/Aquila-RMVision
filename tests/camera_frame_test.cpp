#include "io/camera/frame.hpp"
#include <iostream>
#include <stdexcept>

void expect(bool ok, const char * message) {
  if (!ok) throw std::runtime_error(message);
}
int main() {
  try {
    // Literal physical CFA tiles: channels B=0,G=1,R=2. This independently
    // specifies sensor colors rather than deriving expected data from helpers.
    const int tiles[4][4] = {{2,1,1,0}, {1,0,2,1}, {1,2,0,1}, {0,1,1,2}};
    const io::BayerPattern offset_x[4] = {io::BayerPattern::GRBG,io::BayerPattern::BGGR,
                                         io::BayerPattern::RGGB,io::BayerPattern::GBRG};
    const io::BayerPattern offset_y[4] = {io::BayerPattern::GBRG,io::BayerPattern::RGGB,
                                         io::BayerPattern::BGGR,io::BayerPattern::GRBG};
    const uchar levels[3] = {30,100,200};
    for (int pattern = 0; pattern < 4; ++pattern) {
      io::CameraFrame frame;
      cv::Mat padded(20,24,CV_8UC1);
      frame.raw8 = padded(cv::Rect(2,2,16,16));  // Deliberately non-contiguous.
      frame.bayer = static_cast<io::BayerPattern>(pattern + 1);
      for (int y=0;y<16;++y) for(int x=0;x<16;++x)
        frame.raw8.at<uchar>(y,x)=levels[tiles[pattern][(y%2)*2+x%2]];
      auto check = [](const cv::Mat & bgr) {
        for (int y=2;y<bgr.rows-2;++y) for(int x=2;x<bgr.cols-2;++x)
          expect(bgr.at<cv::Vec3b>(y,x)==cv::Vec3b(30,100,200),"physical red/blue conversion");
      };
      check(io::cameraFrameToBgr(frame));
      expect(io::bayerAtOffset(frame.bayer,1,0)==offset_x[pattern],"odd X CFA offset");
      expect(io::bayerAtOffset(frame.bayer,0,1)==offset_y[pattern],"odd Y CFA offset");
      cv::Mat flipped; cv::flip(frame.raw8,flipped,-1);
      frame.bayer=io::bayerAtOffset(frame.bayer,15,15); frame.raw8=flipped;
      check(io::cameraFrameToBgr(frame));
      const auto clone=frame.raw8.clone();
      frame.raw8.setTo(0); frame.raw8=clone;
      check(io::cameraFrameToBgr(frame));
    }
    bool rejected=false;
    try { io::cameraFrameToBgr({}); } catch(const std::invalid_argument &) {rejected=true;}
    expect(rejected,"reject empty image");
    std::cout << "PASS: camera CFA, odd offsets, stride, flip and owned pixels\n";
    return 0;
  } catch(const std::exception & e) { std::cerr<<e.what()<<'\n';return 1; }
}
