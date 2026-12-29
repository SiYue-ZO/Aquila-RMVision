#include "tasks/bpu/armor_color_cv.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

namespace bpu
{
namespace
{

/// 红域：OpenCV HSV 的 H ∈ [0, 12] ∪ [168, 179]（红色跨 0 点回绕）
constexpr int kHueRedLowMax = 12;
constexpr int kHueRedHighMin = 168;
/// 蓝域：H ∈ [98, 132]。范围略宽于教科书 100~130，用于吸收白平衡偏移
constexpr int kHueBlueMin = 98;
constexpr int kHueBlueMax = 132;

/// 条带在源图上的最小可用宽度（px）：更窄时矫正结果全靠插值，统计不可信
constexpr float kMinStripWidthPx = 2.0f;

/// 沿 a->b 线性插值（t=0 得 a，t=1 得 b）。用于把装甲板 4 角点收缩成灯条条带的 4 角点
inline cv::Point2f lerpPt(const cv::Point2f & a, const cv::Point2f & b, double t)
{
  return cv::Point2f(
    static_cast<float>(a.x + (b.x - a.x) * t), static_cast<float>(a.y + (b.y - a.y) * t));
}

/// 由 BGR 整数直接求 HSV（OpenCV 标度：H∈[0,179]、S,V∈[0,255]，与 cvtColor 同构）
///
/// 避免 cvtColor(BGR2HSV) 的 Mat 分配与逐像素查表开销（实测 29us/目标 @ 32x48）。
/// 与 cvtColor 的差异仅在 ±1 个色相单位（定点 vs 浮点舍入），对阈值判定无影响。
inline void bgr2hsv(int b, int g, int r, int & h, int & s, int & v)
{
  // 显式比较而非 std::max({...})：后者要构造 initializer_list，弱 ARM 上难以内联
  int mx = b, mn = b;
  if (g > mx) mx = g;
  if (r > mx) mx = r;
  if (g < mn) mn = g;
  if (r < mn) mn = r;
  const int delta = mx - mn;
  v = mx;
  s = mx > 0 ? 255 * delta / mx : 0;
  if (delta == 0) {  // 无色相（S=0，随后被 min_sat 剔除）
    h = 0;
    return;
  }
  if (mx == r) {
    h = 30 * (g - b) / delta;
    if (h < 0) h += 180;  // 红色跨 0 点回绕
  } else if (mx == g) {
    h = 30 * (b - r) / delta + 60;
  } else {
    h = 30 * (r - g) / delta + 120;
  }
}

/// 双线性取色（越界按边界复制），返回 BGR。采样网格点可为浮点，避免整数量化误差
///
/// 用裸行指针而非 img.at<Vec3b>(y, x)：后者每次都要重算行指针，4 次取值 = 4 次重算，
/// 在弱 ARM 上是可观的固定开销（采样点数为 O(数百)）。
inline cv::Vec3b sampleBilinear(const cv::Mat & img, float fx, float fy)
{
  const int max_x = img.cols - 1, max_y = img.rows - 1;
  fx = fx < 0.f ? 0.f : (fx > static_cast<float>(max_x) ? static_cast<float>(max_x) : fx);
  fy = fy < 0.f ? 0.f : (fy > static_cast<float>(max_y) ? static_cast<float>(max_y) : fy);
  const int x0 = static_cast<int>(fx), y0 = static_cast<int>(fy);
  const int x1 = x0 + 1 <= max_x ? x0 + 1 : max_x;
  const int y1 = y0 + 1 <= max_y ? y0 + 1 : max_y;
  const float ax = fx - x0, ay = fy - y0;
  const uchar * r0 = img.ptr<uchar>(y0);
  const uchar * r1 = img.ptr<uchar>(y1);
  const uchar * p00 = r0 + x0 * 3;
  const uchar * p01 = r0 + x1 * 3;
  const uchar * p10 = r1 + x0 * 3;
  const uchar * p11 = r1 + x1 * 3;
  cv::Vec3b out;
  for (int k = 0; k < 3; ++k) {
    const float t = p00[k] + (p01[k] - p00[k]) * ax;
    const float b = p10[k] + (p11[k] - p10[k]) * ax;
    out[k] = cv::saturate_cast<uchar>(t + (b - t) * ay);
  }
  return out;
}

/// float 版线性插值（采样内循环用，避免 double 提升）
inline cv::Point2f lerpPtF(const cv::Point2f & a, const cv::Point2f & b, float t)
{
  return cv::Point2f(a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t);
}

}  // namespace

CvColorGrid buildArmorColorGrid(const cv::Point2f pts[4], const CvColorParams & params)
{
  CvColorGrid grid;

  // 装甲板 4 角点（顺序 [左上, 右上, 右下, 左下]）
  const cv::Point2f & tl = pts[0];
  const cv::Point2f & tr = pts[1];
  const cv::Point2f & br = pts[2];
  const cv::Point2f & bl = pts[3];

  const cv::Rect box = cv::boundingRect(std::vector<cv::Point2f>(pts, pts + 4));
  grid.src_box_h = box.height;
  // 目标过小（远距离）或退化（宽/高为零）→ 直接 UNKNOWN，不猜
  if (box.width < 4 || box.height < std::max(1, params.min_box_h)) return grid;

  // 参数防御性收敛，避免 yaml 写错导致除零/空循环
  const double strip_frac = std::min(std::max(params.strip_frac, 0.05), 0.45);
  const double inset_frac = std::min(std::max(params.inset_frac, 0.0), strip_frac - 0.05);

  // ---- ① 由 4 角点插值出左右两条灯条条带的 4 角点 ----
  // 左条带跨 [inset, strip]，右条带跨 [1-strip, 1-inset]（板宽方向归一化）
  const cv::Point2f left_src[4] = {
    lerpPt(tl, tr, inset_frac),  // 条带左上
    lerpPt(tl, tr, strip_frac),  // 条带右上
    lerpPt(bl, br, strip_frac),  // 条带右下
    lerpPt(bl, br, inset_frac),  // 条带左下
  };
  const cv::Point2f right_src[4] = {
    lerpPt(tl, tr, 1.0 - strip_frac),
    lerpPt(tl, tr, 1.0 - inset_frac),
    lerpPt(bl, br, 1.0 - inset_frac),
    lerpPt(bl, br, 1.0 - strip_frac),
  };
  // 退化检查：条带过窄或板高过小 → 矫正结果全靠插值，统计不可信 → UNKNOWN
  const float left_w =
    (cv::norm(left_src[0] - left_src[1]) + cv::norm(left_src[3] - left_src[2])) / 2.0f;
  const float right_w =
    (cv::norm(right_src[0] - right_src[1]) + cv::norm(right_src[3] - right_src[2])) / 2.0f;
  const float plate_h = (cv::norm(tl - bl) + cv::norm(tr - br)) / 2.0f;
  if (left_w < kMinStripWidthPx || right_w < kMinStripWidthPx || plate_h < 2.0f) return grid;

  // ---- ② 条带四边形上的稀疏网格点（几何与取色方式无关，BGR / NV12 两条路径共用）----
  // 本模块只需要色相**统计**，不需要矫正后的图像：直接在四边形上取 X x Y 网格点即可。
  // 采样点沿板宽方向 u 与板高方向 v 均匀分布；四边形按双线性插值定位（灯条近似平行四边形，
  // 与透视矫正的差异远小于判色阈值）。
  const int y_lo = static_cast<int>(std::lround(kCvRowInsetFrac * kCvSamplesY));
  const int y_hi = kCvSamplesY - y_lo;
  const float u_den = static_cast<float>(kCvSamplesX - 1);
  const float v_den = static_cast<float>(kCvSamplesY - 1);

  const cv::Point2f * strips[2] = {left_src, right_src};
  for (const cv::Point2f * q : strips) {
    for (int j = y_lo; j < y_hi; ++j) {
      const float v = static_cast<float>(j) / v_den;
      // 条带在该板高处的左右端点：左 = 左上->左下，右 = 右上->右下
      const cv::Point2f top = lerpPtF(q[0], q[3], v);
      const cv::Point2f bot = lerpPtF(q[1], q[2], v);
      for (int i = 0; i < kCvSamplesX; ++i) {
        grid.pts[grid.n_points++] = lerpPtF(top, bot, static_cast<float>(i) / u_den);
      }
    }
  }
  grid.ok = true;
  return grid;
}

CvColorVote tallyArmorColorVotes(
  const CvColorGrid & grid, const cv::Vec3b * samples, const CvColorParams & params)
{
  CvColorVote out;
  if (!grid.ok || samples == nullptr) return out;
  out.src_box_h = grid.src_box_h;
  out.strip_px = grid.n_points;

  // ---- ③ 逐点算 HSV（整数运算），剔除削顶（过曝）与低饱和（白/灰）采样点 ----
  const int v_clip = std::min(std::max(params.max_value, 1), 255);
  const int s_min = std::min(std::max(params.min_sat, 0), 255);

  for (int i = 0; i < grid.n_points; ++i) {
    int h = 0, s = 0, val = 0;
    bgr2hsv(samples[i][0], samples[i][1], samples[i][2], h, s, val);
    if (val >= v_clip || s < s_min) continue;  // 削顶 / 无颜色信息 → 不计票
    ++out.n_valid;
    if (h <= kHueRedLowMax || h >= kHueRedHighMin) {
      ++out.n_red;
    } else if (h >= kHueBlueMin && h <= kHueBlueMax) {
      ++out.n_blue;
    } else {
      ++out.n_other;  // 黄绿等干扰色
    }
  }

  // 归一化票差（正 = 偏红）；即使判 UNKNOWN 也保留，便于取证分析
  const int votes = out.n_red + out.n_blue;
  const double margin = votes > 0 ? static_cast<double>(out.n_red - out.n_blue) / votes : 0.0;
  out.margin = static_cast<float>(margin);

  // ---- ④ 证据充分性判定：宁返回 UNKNOWN，不猜 ----
  if (out.n_valid < std::max(1, params.min_valid_px)) return out;
  const double valid_frac =
    out.strip_px > 0 ? static_cast<double>(out.n_valid) / out.strip_px : 0.0;
  if (valid_frac < params.min_valid_frac) return out;
  if (std::fabs(margin) < params.min_vote_margin) return out;

  out.color = margin > 0 ? 1 : 0;  // Armor 约定：0=blue, 1=red
  out.valid = true;
  return out;
}

CvColorVote voteArmorColorBgr(
  const cv::Mat & roi_bgr, const cv::Point2f pts_local[4], const CvColorParams & params)
{
  if (roi_bgr.empty() || roi_bgr.type() != CV_8UC3) return {};
  const CvColorGrid grid = buildArmorColorGrid(pts_local, params);
  if (!grid.ok) return {};
  cv::Vec3b samples[kCvMaxSamples];
  for (int i = 0; i < grid.n_points; ++i) {
    samples[i] = sampleBilinear(roi_bgr, grid.pts[i].x, grid.pts[i].y);
  }
  return tallyArmorColorVotes(grid, samples, params);
}

namespace
{
/// NV12 的单个 Y/U/V 采样点 → BGR（BT.601 limited range，与 OpenCV 的 YUV2BGR_NV12 同源系数）
inline cv::Vec3b nv12YuvToBgr(int y, int u, int v)
{
  const int c = y - 16, d = u - 128, e = v - 128;
  const int r = (298 * c + 409 * e + 128) >> 8;
  const int g = (298 * c - 100 * d - 208 * e + 128) >> 8;
  const int b = (298 * c + 516 * d + 128) >> 8;
  return cv::Vec3b(
    cv::saturate_cast<uchar>(b), cv::saturate_cast<uchar>(g), cv::saturate_cast<uchar>(r));
}
}  // namespace

CvColorVote voteArmorColorNv12(
  const cv::Mat & nv12, const cv::Point2f pts_src[4], const CvColorParams & params)
{
  if (nv12.empty() || nv12.type() != CV_8UC1) return {};
  const int src_w = nv12.cols, src_h = nv12.rows / 3 * 2;
  if (src_w < 8 || src_h < 8) return {};

  const CvColorGrid grid = buildArmorColorGrid(pts_src, params);
  if (!grid.ok) return {};

  cv::Vec3b samples[kCvMaxSamples];
  for (int i = 0; i < grid.n_points; ++i) {
    int x = static_cast<int>(std::lround(grid.pts[i].x));
    int y = static_cast<int>(std::lround(grid.pts[i].y));
    x = x < 0 ? 0 : (x >= src_w ? src_w - 1 : x);
    y = y < 0 ? 0 : (y >= src_h ? src_h - 1 : y);
    // NV12 的色度 2x2 共享：x 对齐到偶数即"最近邻色度上采样"，
    // 同时保证 (x, x+1) 是同一条 UV 对（UV 平面为 U,V 交错，U 在前）
    x &= ~1;
    const uchar * uv_row = nv12.ptr<uchar>(src_h + (y >> 1));
    samples[i] = nv12YuvToBgr(nv12.ptr<uchar>(y)[x], uv_row[x], uv_row[x + 1]);
  }
  return tallyArmorColorVotes(grid, samples, params);
}

}  // namespace bpu
