#include "tasks/bpu/bayer_to_nv12.h"
#include <algorithm>
#include <array>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <stdexcept>
#include <vector>

namespace {
void expect(bool condition, const char * message) {
  if (!condition) { std::cerr << message << '\n'; std::exit(1); }
}
int clamp(int v) { return std::clamp(v, 0, 255); }
void check(int layout, int width, int height, int padding) {
  const int stride = width + padding;
  std::vector<uint8_t> raw(stride * height, 0xcd);
  std::vector<uint8_t> actual(width * height * 3 / 2 + 32, 0xee);
  std::vector<uint8_t> expected(width * height * 3 / 2);
  // Fixed independent physical phase assignments, B/G/R channels 0/1/2.
  constexpr int cfa[4][4] = {{2,1,1,0},{1,0,2,1},{1,2,0,1},{0,1,1,2}};
  for (int y = 0; y < height; y += 2) {
    for (int x = 0; x < width; x += 2) {
      const int r = (x*7+y*3+81)%256, b = (x*3+y*5+9)%256;
      const int greens[] = {(x+y+101)%256,(x*2+y+49)%256};
      int green_index = 0;
      for (int p = 0; p < 4; ++p) {
        const int channel = cfa[layout-1][p];
        const int value = channel == 2 ? r : channel == 0 ? b : greens[green_index++];
        raw[(y+p/2)*stride+x+p%2] = value;
      }
      green_index = 0;
      const int mean = (greens[0]+greens[1])/2;
      for (int p = 0; p < 4; ++p) {
        const int g = cfa[layout-1][p] == 1 ? greens[green_index++] : mean;
        expected[(y+p/2)*width+x+p%2] = clamp(16+((66*r+129*g+25*b)>>8));
      }
      const int offset = width*height+y/2*width+x;
      expected[offset] = clamp(128+((-38*r-74*mean+112*b)>>8));
      expected[offset+1] = clamp(128+((112*r-94*mean-18*b)>>8));
    }
  }
  bpu::bayer_to_nv12(raw.data(),stride,actual.data(),width,height,static_cast<bpu::BayerPattern>(layout));
  expect(std::equal(expected.begin(),expected.end(),actual.begin()),"CFA/stride conversion differs from physical sample truth");
  expect(std::all_of(actual.end()-32,actual.end(),[](auto v){return v==0xee;}),"NV12 buffer overrun");
}
}
int main() {
  for (int layout=1;layout<=4;++layout)
    for (int width : {2,6,14,16,18,32,34,1280})
      for (int padding : {0,1,7}) check(layout,width,10,padding);
  uint8_t input[16]{}, output[24]{};
  bool caught = false;
  try { bpu::bayer_to_nv12(input, output, 3, 4, 1); } catch (const std::invalid_argument &) { caught=true; }
  expect(caught,"odd width was accepted");
  caught=false;
  try { bpu::bayer_to_nv12(input, output, 4, 4, 0); } catch (const std::invalid_argument &) { caught=true; }
  expect(caught,"unknown Bayer format was accepted");
  std::cout << "PASS: four CFA phases, padded stride, vector tail and invalid input\n";
}
