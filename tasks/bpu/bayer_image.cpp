#include "bayer_image.hpp"

#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cstdio>
#include <cstddef>

namespace bpu
{
namespace
{
inline uint8_t clip(int v) { return static_cast<uint8_t>(std::clamp(v, 0, 255)); }
inline int yOf(int r, int g, int b) { return 16 + ((66 * r + 129 * g + 25 * b) >> 8); }

inline void unpack(const uint8_t * r0, const uint8_t * r1, int x, int layout,
                   int & r, int & g1, int & g2, int & b)
{
  const int a = r0[x], c1 = r0[x + 1], c2 = r1[x], d = r1[x + 1];
  switch (layout) {
    case 2: g1 = a; b = c1; r = c2; g2 = d; break;       // GBRG
    case 3: g1 = a; r = c1; b = c2; g2 = d; break;       // GRBG
    case 4: b = a; g1 = c1; g2 = c2; r = d; break;       // BGGR
    default: r = a; g1 = c1; g2 = c2; b = d; break;      // RGGB
  }
}

/// Scalar half-size conversion with explicit CFA block sampling（Y 逐块；UV 对 2×2 个块取均值，与
/// bayer_to_nv12 的「色度 4 像素组」语义一致），非 aarch64 平台与对拍共用。
void halfScalar(
  const cv::Mat & raw, int layout, uint8_t * y_plane, uint8_t * uv_plane, int w, int h)
{
  for (int oy = 0; oy < h; ++oy) {
    const uint8_t * r0 = raw.ptr<uint8_t>(2 * oy);
    const uint8_t * r1 = raw.ptr<uint8_t>(2 * oy + 1);
    for (int ox = 0; ox < w; ++ox) {
      int r, g1, g2, b;
      unpack(r0, r1, 2 * ox, layout, r, g1, g2, b);
      y_plane[static_cast<size_t>(oy) * w + ox] = clip(yOf(r, (g1 + g2) >> 1, b));
    }
  }
  for (int oy = 0; oy < h; oy += 2) {
    uint8_t * dst = uv_plane + static_cast<size_t>(oy / 2) * w;
    for (int ox = 0; ox < w; ox += 2) {
      int rs = 0, gs = 0, bs = 0;
      for (int dy = 0; dy < 2; ++dy) {
        const uint8_t * r0 = raw.ptr<uint8_t>(2 * (oy + dy));
        const uint8_t * r1 = raw.ptr<uint8_t>(2 * (oy + dy) + 1);
        for (int dx = 0; dx < 2; ++dx) {
          int r, g1, g2, b;
          unpack(r0, r1, 2 * (ox + dx), layout, r, g1, g2, b);
          rs += r;
          gs += (g1 + g2) >> 1;
          bs += b;
        }
      }
      const int r = rs >> 2, g = gs >> 2, b = bs >> 2;
      dst[ox] = clip(128 + ((-38 * r - 74 * g + 112 * b) >> 8));
      dst[ox + 1] = clip(128 + ((112 * r - 94 * g - 18 * b) >> 8));
    }
  }
}



/// BayerPattern → OpenCV 去马赛克码。
///
/// 陷阱：OpenCV 的 Bayer 码名与「(0,0) 首字母」的直觉命名并不一致（其头文件自注
/// `COLOR_BayerRG2BGR` equivalent to BGGR），凭名字推断必然错一半。此表唯一依据是实测：
/// 按某排布合成纯色 RAW → 用该码去马赛克 → 能还原原色者才算对（四种排布逐一验过）。
///   RGGB(1)→BayerBG2BGR  GBRG(2)→BayerGR2BGR  GRBG(3)→BayerGB2BGR  BGGR(4)→BayerRG2BGR
/// 写错的后果：R/B 整体互换 → 传统判色与 BGR 派生灰度全部跟着错；
/// 而且「ROI 与全帧一致」这类自洽测试发现不了，必须靠 tests/bayer_image_test.cpp 的
/// [0] 组纯色反解（表与码同步写反时也会失败）兜底。
int bayerToBgrCode(int layout)
{
  switch (layout) {
    case 2: return cv::COLOR_BayerGR2BGR;  // GBRG
    case 3: return cv::COLOR_BayerGB2BGR;  // GRBG
    case 4: return cv::COLOR_BayerRG2BGR;  // BGGR
    default: return cv::COLOR_BayerBG2BGR; // RGGB
  }
}

cv::Rect alignedRoi(const cv::Mat & raw, const cv::Rect & requested)
{
  cv::Rect roi = requested & cv::Rect(0, 0, raw.cols, raw.rows);
  roi.x &= ~1;
  roi.y &= ~1;
  roi.width &= ~1;
  roi.height &= ~1;
  if (roi.width < 4 || roi.height < 4) return {};
  return roi;
}
}  // namespace

cv::Mat bayerToNv12Half(const cv::Mat & raw, int layout)
{
  if (layout < 1 || layout > 4 || raw.empty() || raw.type() != CV_8UC1 || !raw.isContinuous() ||
      (raw.cols & 1) || (raw.rows & 1)) return {};
  const int w = raw.cols / 2, h = raw.rows / 2;
  if ((w & 1) || (h & 1)) return {};
  cv::Mat out(h * 3 / 2, w, CV_8UC1);
  uint8_t * y = out.data;
  uint8_t * uv = y + static_cast<size_t>(w) * h;
  halfScalar(raw, layout, y, uv, w, h);
  return out;
}

cv::Mat bayerRoiToBgr(
  const cv::Mat & raw, const cv::Rect & requested, int layout, cv::Rect & actual)
{
  if (layout < 1 || layout > 4 || raw.empty() || raw.type() != CV_8UC1) { actual = {}; return {}; }
  actual = alignedRoi(raw, requested);
  if (actual.empty()) return {};
  cv::Mat bgr;
  cv::cvtColor(raw(actual), bgr, bayerToBgrCode(layout));
  return bgr;
}

cv::Mat bayerRoiToGray(
  const cv::Mat & raw, const cv::Rect & requested, int layout, cv::Rect & actual)
{
  cv::Mat bgr = bayerRoiToBgr(raw, requested, layout, actual);
  if (bgr.empty()) return {};
  cv::Mat gray;
  cv::cvtColor(bgr, gray, cv::COLOR_BGR2GRAY);
  return gray;
}
}  // namespace bpu
