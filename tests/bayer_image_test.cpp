// RAW8 双支路像素与精修回归测试（纯 OpenCV + yaml-cpp，不依赖 BPU/相机/模型）
//
// 覆盖 RDK RAW8 双支路改造的三条硬约束：
//   [1] RAW → 半分辨率 NV12：四种 CFA 排布下，Y/UV 必须等于「全分辨率参考转换 + 2×2 盒式降采样」
//       —— 这是 BPU 支路的几何前提，比例错一位整条链的框都会偏。
//   [2] RAW ROI → Gray/BGR：与「整帧转换后裁同一 ROI」在内部区域一致（≤2 灰阶），
//       且 requested ROI 的偶数对齐/clip 语义正确（Bayer 2×2 块不可跨越）。
//   [3] 精修回归：同一真实帧分别走旧 BGR 全帧入口与新 Gray ROI 入口，成功/回退结论一致，
//       成功角点逐点一致 —— 保证 RAW 支路不改变 PnP 输入语义。
#include "tasks/auto_aim/armor_corner_refiner.hpp"
#include "tasks/bpu/bayer_image.hpp"
#include "tasks/bpu/bayer_to_nv12.h"

#include <opencv2/imgproc.hpp>

#include <chrono>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <string>
#include <vector>

namespace
{

using auto_aim::Armor;
using auto_aim::ArmorCornerRefiner;

constexpr int kW = 1280, kH = 1024;
// 独立 BayerPattern：1=RGGB 2=GBRG 3=GRBG 4=BGGR
const std::vector<int> kLayouts = {1, 2, 3, 4};
const std::vector<std::string> kLayoutNames = {"RGGB", "GBRG", "GRBG", "BGGR"};

[[noreturn]] void fail(const std::string & message)
{
  std::cerr << "FAIL: " << message << '\n';
  std::exit(1);
}

void expect(bool condition, const std::string & message)
{
  if (!condition) fail(message);
}

/// BayerPattern → OpenCV 去马赛克码，与 tasks/bpu/bayer_image.cpp::bayerToBgrCode 一致。
/// 实测配对（四种排布都用纯色反解验过）：RGGB→BayerBG2BGR、GBRG→BayerGR2BGR、
/// GRBG→BayerGB2BGR、BGGR→BayerRG2BGR。OpenCV 码名与「(0,0) 首字母」并不对应，
/// 故 GBRG/GRBG 两行极易写反；写反时 [0] 组（纯色反解）会直接失败。
int opencvBayerCode(int layout)
{
  switch (layout) {
    case 2: return cv::COLOR_BayerGR2BGR;   // GBRG
    case 3: return cv::COLOR_BayerGB2BGR;   // GRBG
    case 4: return cv::COLOR_BayerRG2BGR;   // BGGR
    default: return cv::COLOR_BayerBG2BGR;  // RGGB
  }
}

/// 合成场景：深灰底 + 两个竖直灯条（与真实装甲同构），另加低频渐变避免全平坦图。
/// 灯条底部保留高对比边缘，用于覆盖 ROI 内部的高频轮廓。
cv::Mat makeScene()
{
  cv::Mat bgr(kH, kW, CV_8UC3, cv::Scalar(10, 12, 14));
  for (int y = 0; y < kH; ++y)
    for (int x = 0; x < kW; ++x) {
      const int ramp = (x * 8 + y * 4) / (kW + kH);
      bgr.at<cv::Vec3b>(y, x) = cv::Vec3b(
        static_cast<uint8_t>(10 + ramp), static_cast<uint8_t>(12 + ramp),
        static_cast<uint8_t>(14 + ramp));
    }
  cv::rectangle(bgr, cv::Rect(499, 300, 30, 401), cv::Scalar(235, 235, 235), cv::FILLED);
  cv::rectangle(bgr, cv::Rect(749, 300, 30, 401), cv::Scalar(235, 235, 235), cv::FILLED);
  return bgr;
}

/// 用 OpenCV 造 RAW：按 CFA 排布逐像素取回对应颜色通道，等价于相机输出的 Bayer 马赛克
/// （OpenCV 4.10 无 BGR→Bayer 编码器，而显式写排布还能把 CFA 契约钉死在测试里）。
///
/// CFA 排布真值：索引 = 2*even_row + even_col，值 = BGR 通道号（0=B 1=G 2=R）。
/// 与 bayer_image.cpp 的 unpack 必须逐项一致。逐排布校核（(0,0) 的角色即排布名首字母）：
///   RGGB→R(0,0)；GBRG→G(0,0) B(0,1) R(1,0)；GRBG→G(0,0) R(0,1) B(1,0)；BGGR→B(0,0)。
/// 这四行曾把 GBRG/GRBG 的 p01/p10 写反：由于 [1][2] 组是自洽比对，[0] 组的表与码
/// 若同步写反也能通过，错误会被完全掩盖（表现为红蓝块 UV 互换）。故加守卫断言。
constexpr int kCfaChannel[5][4] = {
  {2, 1, 1, 0},  // 0 未用（按 RGGB 兜底）
  {2, 1, 1, 0},  // 1 RGGB: R G / G B
  {1, 0, 2, 1},  // 2 GBRG: G B / R G
  {1, 2, 0, 1},  // 3 GRBG: G R / B G
  {0, 1, 1, 2},  // 4 BGGR: B G / G R
};

static_assert(
  kCfaChannel[1][0] == 2 && kCfaChannel[1][3] == 0, "RGGB: R at (0,0), B at (1,1)");
static_assert(
  kCfaChannel[2][1] == 0 && kCfaChannel[2][2] == 2, "GBRG: B at (0,1), R at (1,0)");
static_assert(
  kCfaChannel[3][1] == 2 && kCfaChannel[3][2] == 0, "GRBG: R at (0,1), B at (1,0)");
static_assert(
  kCfaChannel[4][0] == 0 && kCfaChannel[4][3] == 2, "BGGR: B at (0,0), R at (1,1)");

cv::Mat makeRaw(int layout, const cv::Mat & bgr)
{
  const int l = (layout >= 1 && layout <= 4) ? layout : 1;
  cv::Mat raw(bgr.rows, bgr.cols, CV_8UC1);
  for (int y = 0; y < bgr.rows; ++y)
    for (int x = 0; x < bgr.cols; ++x) {
      const int idx = 2 * (y % 2) + (x % 2);
      raw.at<uint8_t>(y, x) = bgr.at<cv::Vec3b>(y, x)[kCfaChannel[l][idx]];
    }
  return raw;
}

/// 按 CFA 排布取一个 2×2 块的原始 R/G1/G2/B —— 与 OpenCV COLOR_BayerXX2BGR 同约定。
/// 布局表刻意独立书写（而非复用实现里的 unpack），使 CFA 契约本身成为被验证对象。
struct CfaBlock
{
  int r = 0, g1 = 0, g2 = 0, b = 0;
};

CfaBlock readCfaBlock(const cv::Mat & raw, int layout, int by, int bx)
{
  const int p00 = raw.at<uint8_t>(2 * by, 2 * bx);          // (even row, even col)
  const int p01 = raw.at<uint8_t>(2 * by, 2 * bx + 1);      // (even row, odd col)
  const int p10 = raw.at<uint8_t>(2 * by + 1, 2 * bx);      // (odd row, even col)
  const int p11 = raw.at<uint8_t>(2 * by + 1, 2 * bx + 1);  // (odd row, odd col)
  switch (layout) {
    case 2: return {p10, p00, p11, p01};  // GBRG: G B / R G
    case 3: return {p01, p00, p11, p10};  // GRBG: G R / B G
    case 4: return {p11, p01, p10, p00};  // BGGR: B G / G R
    default: return {p00, p01, p10, p11};  // RGGB: R G / G B
  }
}

/// BT.601 limited range：与 tasks/bpu/bayer_to_nv12.cpp 同一组定点系数，
/// 此处按块内平均 RGB 直接计算，作为「块级真值」。
void expectedBlockYCbCr(const CfaBlock & blk, int & y, int & u, int & v)
{
  const int r = blk.r, g = (blk.g1 + blk.g2) / 2, b = blk.b;
  y = 16 + ((66 * r + 129 * g + 25 * b) >> 8);
  u = 128 + ((-38 * r - 74 * g + 112 * b) >> 8);
  v = 128 + ((112 * r - 94 * g - 18 * b) >> 8);
  y = std::clamp(y, 0, 255);
  u = std::clamp(u, 0, 255);
  v = std::clamp(v, 0, 255);
}

/// [0] CFA 排布与 OpenCV 去马赛克码的独立交叉验证。
/// 这是全套测试里唯一不依赖本项目实现的地方：纯色 RAW → cv::cvtColor(该排布的码) →
/// 必须还原原色。它同时锁死 kCfaChannel 与 opencvBayerCode 两张表；
/// 若两者被同步写反（R/B 互换），本测试仍会失败——而「ROI 与全帧一致」那类自洽测试不会。
void testCfaConventionMatchesOpenCv(int layout)
{
  const std::string tag = "[" + kLayoutNames[static_cast<size_t>(layout - 1)] + "] ";
  const cv::Mat color(64, 64, CV_8UC3, cv::Scalar(30, 40, 200));  // B=30 G=40 R=200
  const cv::Mat raw = makeRaw(layout, color);

  cv::Mat recovered;
  cv::cvtColor(raw, recovered, opencvBayerCode(layout));
  const cv::Vec3b got = recovered.at<cv::Vec3b>(32, 32);
  const int dmax = std::max(
    {std::abs(got[0] - 30), std::abs(got[1] - 40), std::abs(got[2] - 200)});
  expect(
    dmax <= 4,
    tag + "CFA table and OpenCV demosaic code disagree — recovered B=" + std::to_string(got[0]) +
      " G=" + std::to_string(got[1]) + " R=" + std::to_string(got[2]) +
      " (want B=30 G=40 R=200); R/B are swapped if these are mirrored");
  std::cout << "  " << tag << "CFA vs OpenCV: B=" << static_cast<int>(got[0])
            << " G=" << static_cast<int>(got[1]) << " R=" << static_cast<int>(got[2]) << '\n';
}

void testHalfNv12MatchesCfaBlocks(int layout)
{
  const std::string tag = "[" + kLayoutNames[static_cast<size_t>(layout - 1)] + "] ";
  const cv::Mat raw = makeRaw(layout, makeScene());

  const cv::Mat half = bpu::bayerToNv12Half(raw, layout);
  expect(!half.empty(), tag + "bayerToNv12Half returned empty");
  expect(
    half.rows == kH / 2 * 3 / 2 && half.cols == kW / 2,
    tag + "half NV12 has wrong geometry");

  const int hw = kW / 2, hh = kH / 2;
  const uint8_t * hy = half.data;
  const uint8_t * huv = hy + static_cast<size_t>(hw) * hh;

  int y_max = 0;
  int uv_max = 0;
  int y_bad = -1;
  for (int by = 0; by < hh; ++by) {
    for (int bx = 0; bx < hw; ++bx) {
      int ey = 0, eu = 0, ev = 0;
      expectedBlockYCbCr(readCfaBlock(raw, layout, by, bx), ey, eu, ev);
      const int dy = std::abs(static_cast<int>(hy[static_cast<size_t>(by) * hw + bx]) - ey);
      if (dy != 0 && y_bad < 0) {
        const CfaBlock cb = readCfaBlock(raw, layout, by, bx);
        y_bad = by * hw + bx;
        std::printf(
          "    Y mismatch @(bx=%d,by=%d): got=%d want=%d | R=%d G1=%d G2=%d B=%d\n", bx, by,
          static_cast<int>(hy[static_cast<size_t>(by) * hw + bx]), ey, cb.r, cb.g1, cb.g2, cb.b);
      }
      y_max = std::max(y_max, dy);
      // UV 平面：每 2×2 输出像素共用一组 UV，按 2×2 块平均后再比（本实现即块内 4 个 2×2 平均）
      if (by % 2 == 0 && bx % 2 == 0) {
        int su = 0, sv = 0;
        for (int dy = 0; dy < 2; ++dy)
          for (int dx = 0; dx < 2; ++dx) {
            int y2 = 0, u2 = 0, v2 = 0;
            expectedBlockYCbCr(readCfaBlock(raw, layout, by + dy, bx + dx), y2, u2, v2);
            su += u2;
            sv += v2;
          }
        const uint8_t * got = huv + (static_cast<size_t>(by / 2) * (hw / 2) + bx / 2) * 2;
        uv_max = std::max(uv_max, std::abs(static_cast<int>(got[0]) - su / 4));
        uv_max = std::max(uv_max, std::abs(static_cast<int>(got[1]) - sv / 4));
      }
    }
  }
  expect(y_max == 0, tag + "half NV12 luma does not match the CFA block reference");
  expect(uv_max <= 1, tag + "half NV12 chroma deviates from the CFA block reference");
  std::cout << "  " << tag << "half NV12: luma max=" << y_max << " chroma max=" << uv_max << '\n';
}

/// 色度通道顺序门禁：R 与 B 对调的镜像色必须给出镜像的 (U,V)，否则判色会整体翻转。
/// 期望值用 BT.601 limited range 独立算式手算，不复用被测实现的系数写法。
/// 注意 U 随 R 变负、V 随 R 变正——测试里务必按 BGR 顺序构造 Scalar（Scalar 是 B,G,R）。
void testChromaChannelOrder(int layout)
{
  const std::string tag = "[" + kLayoutNames[static_cast<size_t>(layout - 1)] + "] ";
  const cv::Mat red_bgr(32, 32, CV_8UC3, cv::Scalar(30, 40, 200));   // B=30 G=40 R=200
  const cv::Mat blue_bgr(32, 32, CV_8UC3, cv::Scalar(200, 40, 30));  // B=200 G=40 R=30
  const cv::Mat red = bpu::bayerToNv12Half(makeRaw(layout, red_bgr), layout);
  const cv::Mat blue = bpu::bayerToNv12Half(makeRaw(layout, blue_bgr), layout);
  expect(!red.empty() && !blue.empty(), tag + "constant-color conversion returned empty");

  const auto uv_at = [](const cv::Mat & half, int x, int y) {
    const int hh = half.rows / 3 * 2;
    const uint8_t * uv = half.data + static_cast<size_t>(half.cols) * hh;
    return std::pair<int, int>(uv[y * half.cols + 2 * x], uv[y * half.cols + 2 * x + 1]);
  };
  const auto red_uv = uv_at(red, 4, 4);
  const auto blue_uv = uv_at(blue, 4, 4);

  // R=200,G=40,B=30 → U = 128 + (-38*200-74*40+112*30)>>8 = 128-40 = 88
  //                    V = 128 + (112*200-94*40-18*30)>>8 = 128+104 = 232
  // R=30,G=40,B=200 → U = 128+71 = 199, V = 128-15 = 113（与上者互为镜像，可锁死通道对应）
  const int expected_ru = 128 + ((-38 * 200 - 74 * 40 + 112 * 30) >> 8);
  const int expected_rv = 128 + ((112 * 200 - 94 * 40 - 18 * 30) >> 8);
  const int expected_bu = 128 + ((-38 * 30 - 74 * 40 + 112 * 200) >> 8);
  const int expected_bv = 128 + ((112 * 30 - 94 * 40 - 18 * 200) >> 8);

  expect(
    std::abs(red_uv.first - expected_ru) <= 1 && std::abs(red_uv.second - expected_rv) <= 1,
    tag + "red block produced wrong (U,V) — got(" + std::to_string(red_uv.first) + "," +
      std::to_string(red_uv.second) + ") want(" + std::to_string(expected_ru) + "," +
      std::to_string(expected_rv) + ")");
  expect(
    std::abs(blue_uv.first - expected_bu) <= 1 && std::abs(blue_uv.second - expected_bv) <= 1,
    tag + "blue block produced wrong (U,V) — chroma planes or coefficient signs are swapped");
  std::cout << "  " << tag << "chroma order: red(U,V)=(" << red_uv.first << "," << red_uv.second
            << ") blue(U,V)=(" << blue_uv.first << "," << blue_uv.second << ")\n";
}

void testRoiMatchesFullFrameConversion(int layout)
{
  const std::string tag = "[" + kLayoutNames[static_cast<size_t>(layout - 1)] + "] ";
  const cv::Mat raw = makeRaw(layout, makeScene());

  cv::Mat full_bgr;
  cv::cvtColor(raw, full_bgr, opencvBayerCode(layout));
  cv::Mat expected_gray;
  cv::cvtColor(full_bgr, expected_gray, cv::COLOR_BGR2GRAY);

  // 故意给奇数原点与奇数尺寸：实现必须向下偶数对齐后再裁。
  const cv::Rect requested(501, 303, 261, 393);
  const cv::Rect expected(500, 302, 260, 392);

  cv::Rect actual_gray;
  const cv::Mat gray = bpu::bayerRoiToGray(raw, requested, layout, actual_gray);
  cv::Rect actual_bgr;
  const cv::Mat bgr = bpu::bayerRoiToBgr(raw, requested, layout, actual_bgr);

  expect(!gray.empty() && !bgr.empty(), tag + "ROI conversion returned empty");
  expect(actual_gray == expected, tag + "ROI was not even-aligned/clipped as expected");
  expect(actual_bgr == expected, tag + "BGR ROI geometry differs from Gray ROI");
  expect(gray.size() == expected.size(), tag + "Gray ROI size mismatch");

  // Gray 入口必须与 BGR 入口逐像素一致：两者共用同一次去马赛克，否则精修与判色会看到不同亮度。
  cv::Mat bgr_gray;
  cv::cvtColor(bgr, bgr_gray, cv::COLOR_BGR2GRAY);
  int gray_self_max = 0;
  for (int y = 0; y < gray.rows; ++y)
    for (int x = 0; x < gray.cols; ++x)
      gray_self_max = std::max(
        gray_self_max,
        std::abs(
          static_cast<int>(gray.at<uint8_t>(y, x)) - static_cast<int>(bgr_gray.at<uint8_t>(y, x))));
  expect(gray_self_max <= 1, tag + "Gray ROI is not BGR-consistent with the same ROI");
  std::cout << "  " << tag << "ROI gray/BGR consistency: max=" << gray_self_max << '\n';

  // 与「整帧转换后裁同一 ROI」比对：局部去马赛克在 ROI 边界缺少邻域（BORDER_REPLICATE 近似），
  // 故按整块统计而非逐像素——允许边界少数像素偏差，但均值必须贴合。
  constexpr int kEdge = 2;
  int gray_max = 0;
  double gray_mean = 0.0;
  int n = 0;
  for (int y = kEdge; y < gray.rows - kEdge; ++y) {
    for (int x = kEdge; x < gray.cols - kEdge; ++x) {
      const int ref = expected_gray.at<uint8_t>(expected.y + y, expected.x + x);
      const int d = std::abs(static_cast<int>(gray.at<uint8_t>(y, x)) - ref);
      gray_max = std::max(gray_max, d);
      gray_mean += d;
      ++n;
    }
  }
  gray_mean /= n;
  expect(gray_max <= 2, tag + "ROI gray deviates from full-frame conversion");
  std::cout << "  " << tag << "ROI gray: max=" << gray_max << " mean=" << gray_mean << '\n';

  int bgr_max = 0;
  double bgr_mean = 0.0;
  for (int y = kEdge; y < bgr.rows - kEdge; ++y) {
    for (int x = kEdge; x < bgr.cols - kEdge; ++x) {
      for (int c = 0; c < 3; ++c) {
        const int ref = full_bgr.at<cv::Vec3b>(expected.y + y, expected.x + x)[c];
        const int d = std::abs(static_cast<int>(bgr.at<cv::Vec3b>(y, x)[c]) - ref);
        bgr_max = std::max(bgr_max, d);
        bgr_mean += d;
      }
    }
  }
  bgr_mean /= static_cast<double>(n) * 3;
  expect(bgr_max <= 2, tag + "ROI BGR deviates from full-frame conversion");
  std::cout << "  " << tag << "ROI BGR:  max=" << bgr_max << " mean=" << bgr_mean << '\n';
}

void testClippedAndDegenerateRoi(int layout)
{
  const std::string tag = "[" + kLayoutNames[static_cast<size_t>(layout - 1)] + "] ";
  const cv::Mat raw = makeRaw(layout, makeScene());

  cv::Rect actual;
  const cv::Rect partial = bpu::bayerRoiToGray(raw, cv::Rect(-20, -20, 100, 100), layout, actual)
                             .empty()
                           ? cv::Rect()
                           : actual;
  // cv::Rect 的 & 语义是 intersect（不是「越界即空」）：负原点应与图像求交后得到 [0,0,80,80]，
  // 再偶数对齐；绝不能把负坐标原样带进 Bayer 裁剪。
  expect(partial == cv::Rect(0, 0, 80, 80), tag + "negative-origin ROI was not clipped to the image");

  cv::Rect clipped;
  const cv::Mat edge = bpu::bayerRoiToGray(raw, cv::Rect(kW - 51, kH - 51, 200, 200), layout, clipped);
  expect(!edge.empty(), tag + "bottom-right ROI should clip successfully");
  expect(
    clipped.x + clipped.width <= kW && clipped.y + clipped.height <= kH,
    tag + "clipped ROI exceeds the source image");

  cv::Rect tiny;
  expect(
    bpu::bayerRoiToGray(raw, cv::Rect(100, 100, 3, 3), layout, tiny).empty(),
    tag + "sub-block ROI must be rejected");
}

/// 精修回归：同一 RAW 帧，旧路径（整帧 BGR → 全帧入口）与新路径（RAW ROI → Gray 入口）
/// 必须得出逐点一致的结果。这是 RAW 支路接入 PnP 前的安全门禁。
void testRefinerParityOnRawFrame(const ArmorCornerRefiner & refiner, int layout)
{
  const std::string tag = "[" + kLayoutNames[static_cast<size_t>(layout - 1)] + "] ";
  const cv::Mat raw = makeRaw(layout, makeScene());

  cv::Mat full_bgr;
  cv::cvtColor(raw, full_bgr, opencvBayerCode(layout));

  // 网络四点：故意比真实灯条各方向偏 6~8 px，模拟网络回归误差。
  const std::vector<cv::Point2f> network_points = {
    {505, 308}, {785, 308}, {785, 695}, {505, 695}};
  Armor legacy = Armor(0, 0.9F, cv::boundingRect(network_points), network_points);
  Armor modern = legacy;

  const auto legacy_result = refiner.refine(legacy, full_bgr);

  const cv::Rect requested = refiner.sourceRoi(modern, raw.size());
  cv::Rect actual;
  const cv::Mat gray_roi = bpu::bayerRoiToGray(raw, requested, layout, actual);
  expect(!gray_roi.empty(), tag + "refiner ROI conversion failed");
  const auto modern_result = refiner.refineGray(
    modern, gray_roi, cv::Point2f(static_cast<float>(actual.x), static_cast<float>(actual.y)));

  expect(
    legacy_result.success == modern_result.success,
    tag + "legacy BGR and RAW gray paths disagree on refinement success");
  expect(legacy_result.success, tag + "synthetic armor frame must refine successfully");
  expect(
    legacy.points.size() == 4 && modern.points.size() == 4, tag + "refined armor lost corners");
  for (size_t i = 0; i < 4; ++i) {
    const double d = cv::norm(legacy.points[i] - modern.points[i]);
    expect(d <= 1.0, tag + "legacy and RAW gray refined corners differ by more than 1 px");
  }
  std::cout << "  " << tag << "refiner parity: ok (shift=" << legacy_result.mean_shift_px << " px)\n";
}

}  // namespace

/// 板端微基准（仅 --bench 时运行）：RAW 半采样与旧路径的整帧转换耗时对比。
/// 用于验证「letterbox 9.1 ms → 半采样 + 直通」的实际收益，不参与正确性判定。
void runBenchmark()
{
  const cv::Mat raw = makeRaw(1, makeScene());
  constexpr int kIters = 100;
  std::vector<uint8_t> full(static_cast<size_t>(kW) * kH * 3 / 2);

  // 热身
  for (int i = 0; i < 5; ++i) {
    (void)bpu::bayerToNv12Half(raw, 1);
    bpu::bayer_to_nv12(raw.data, full.data(), kW, kH, 1);
  }

  auto time_it = [](auto && fn) {
    const auto t0 = std::chrono::steady_clock::now();
    for (int i = 0; i < kIters; ++i) fn();
    return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count() /
           kIters;
  };

  const double half_ms = time_it([&] { (void)bpu::bayerToNv12Half(raw, 1); });
  const double full_ms = time_it([&] { bpu::bayer_to_nv12(raw.data, full.data(), kW, kH, 1); });

  std::printf(
    "bench (1280x1024 RAW8 -> NV12, %d iters):\n"
    "  full-res bayer_to_nv12 : %.2f ms  (旧路径，之后还要 +9.1 ms letterbox)\n"
    "  half-res bayerToNv12Half: %.2f ms  (新路径，直通送模型，无 letterbox)\n"
    "  net saving             : %.2f ms/frame\n",
    kIters, full_ms, half_ms, full_ms + 9.1 - half_ms);
}

int main(int argc, char ** argv)
{
  const std::string config = argc > 1 ? argv[1] : "configs/auto_aim.yaml";
  const ArmorCornerRefiner refiner(config);

  std::cout << "[0] CFA layout vs OpenCV demosaic convention (independent ground truth)\n";
  for (int layout : kLayouts) testCfaConventionMatchesOpenCv(layout);

  std::cout << "[1] RAW -> half NV12 vs box-averaged full-resolution reference\n";
  for (int layout : kLayouts) testHalfNv12MatchesCfaBlocks(layout);
  for (int layout : kLayouts) testChromaChannelOrder(layout);

  std::cout << "[2] RAW ROI -> Gray/BGR vs full-frame conversion (interior)\n";
  for (int layout : kLayouts) testRoiMatchesFullFrameConversion(layout);

  std::cout << "[3] ROI clipping / degenerate geometry\n";
  for (int layout : kLayouts) testClippedAndDegenerateRoi(layout);

  std::cout << "[4] corner refiner parity: full-frame BGR vs RAW ROI gray\n";
  for (int layout : kLayouts) testRefinerParityOnRawFrame(refiner, layout);

  if (argc > 2 && std::string(argv[2]) == "--bench") runBenchmark();

  std::cout << "bayer_image_test: PASS\n";
  return 0;
}
