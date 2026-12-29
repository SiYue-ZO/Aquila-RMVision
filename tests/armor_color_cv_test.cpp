/// 传统视觉判色模块（tasks/bpu/armor_color_cv.cpp）的合成图单元测试
///
/// 特点：**不依赖 BPU / OpenVINO / 相机 / 模型**，纯 OpenCV 合成图 + 断言，
/// 因此在 nuc / arm / rdk 三个平台都能编译运行（见顶层 CMakeLists 的 armor_color_cv_src）。
///
/// 覆盖场景：
///   - 蓝/红纯净灯条（轴对齐 / 旋转 / 透视）
///   - 灯条核心过曝削顶（边缘保留彩色 halo）—— 现场最主要的失效模式
///   - 灯条完全削顶（全白）→ 必须判 UNKNOWN 而非瞎猜
///   - 运动模糊（均值核）
///   - 白平衡偏移（灯条被洗淡）
///   - 单侧灯条不发光
///   - 目标过小（远距离）→ 必须判 UNKNOWN
///   - 干扰色（绿色灯条）→ 必须判 UNKNOWN，绝不许强判蓝/红
///   - 中间白色数字面板：验证条带采样确实把它排除了
///
/// 用法：./build/armor_color_cv_test   （退出码 = 失败用例数）

#include "tasks/bpu/armor_color_cv.hpp"

#include <fmt/format.h>

#include <cmath>
#include <opencv2/opencv.hpp>
#include <string>
#include <vector>

namespace
{

constexpr int kColorBlue = 0;  // Armor 约定
constexpr int kColorRed = 1;

/// 蓝/红灯条颜色（BGR）。**刻意不取满饱和值**：V=255 会被削顶剔除逻辑排除，
/// 这里取 V=220 代表"未过曝的灯条"，削顶场景由 edge_frac 单独模拟。
const cv::Scalar kBarBlue(220, 60, 20);
const cv::Scalar kBarRed(20, 40, 220);
/// 白平衡偏移后的蓝灯条（被洗淡，但色相仍在蓝域）
const cv::Scalar kBarBlueWashed(220, 140, 120);
/// 干扰色：绿色灯条
const cv::Scalar kBarGreen(40, 200, 40);

cv::Point2f lerpPt(const cv::Point2f & a, const cv::Point2f & b, double t)
{
  return cv::Point2f(
    static_cast<float>(a.x + (b.x - a.x) * t), static_cast<float>(a.y + (b.y - a.y) * t));
}

/// 由板宽方向的比例区间 [f0, f1] 切出一个条带四边形（pts 顺序 = [左上, 右上, 右下, 左下]）
void bandQuad(const cv::Point2f pts[4], double f0, double f1, cv::Point2f out[4])
{
  out[0] = lerpPt(pts[0], pts[1], f0);
  out[1] = lerpPt(pts[0], pts[1], f1);
  out[2] = lerpPt(pts[3], pts[2], f1);
  out[3] = lerpPt(pts[3], pts[2], f0);
}

void fillQuad(cv::Mat & img, const cv::Point2f q[4], const cv::Scalar & c)
{
  std::vector<cv::Point> p;
  p.reserve(4);
  for (int i = 0; i < 4; ++i) p.emplace_back(cvRound(q[i].x), cvRound(q[i].y));
  cv::fillConvexPoly(img, p, c, cv::LINE_AA);
}

/// 合成用例描述
struct SynthSpec
{
  cv::Point2f pts[4]{};  // 装甲板 4 角点（画布坐标）
  cv::Scalar bar = kBarBlue;
  /// 灯条"仍保持彩色"的边缘比例：0.5 = 整条彩色；越小 = 核心过曝削顶越严重；0 = 全白
  double edge_frac = 0.5;
  bool color_left = true;
  bool color_right = true;
  int blur_ksize = 0;                  // >1 时整图均值模糊（模拟运动模糊）
  cv::Scalar panel = {215, 215, 215};  // 中间白色数字面板
  int canvas_w = 320;
  int canvas_h = 240;
  cv::Scalar bg = {70, 70, 70};
};

cv::Mat renderSynth(const SynthSpec & s)
{
  cv::Mat img(s.canvas_h, s.canvas_w, CV_8UC3, s.bg);

  // 装甲板底色（深灰）：条带正确内缩时不应采到板外背景
  cv::Point2f plate[4];
  for (int i = 0; i < 4; ++i) plate[i] = s.pts[i];
  fillQuad(img, plate, cv::Scalar(35, 35, 35));

  // 灯条占板宽 [0, 0.30]（左）与 [0.70, 1.0]（右）
  constexpr double kBarHi = 0.30;
  auto drawBar = [&](bool left, bool colored) {
    const double f0 = left ? 0.0 : 1.0 - kBarHi;
    const double f1 = left ? kBarHi : 1.0 - 0.0;
    const double span = f1 - f0;
    cv::Point2f q[4];
    bandQuad(s.pts, f0, f1, q);
    fillQuad(img, q, cv::Scalar(255, 255, 255));  // 过曝削顶 / 不发光 → 白
    if (!colored || s.edge_frac <= 0.0) return;
    bandQuad(s.pts, f0, f0 + span * s.edge_frac, q);  // 外侧彩色 halo
    fillQuad(img, q, s.bar);
    bandQuad(s.pts, f1 - span * s.edge_frac, f1, q);  // 内侧彩色 halo
    fillQuad(img, q, s.bar);
  };
  drawBar(true, s.color_left);
  drawBar(false, s.color_right);

  // 中间数字面板（白底黑字）：条带采样必须排除它，否则白板会稀释票数
  cv::Point2f panel_q[4];
  bandQuad(s.pts, 0.34, 0.66, panel_q);
  fillQuad(img, panel_q, s.panel);
  {
    std::vector<cv::Point> pc;
    pc.reserve(4);
    for (int i = 0; i < 4; ++i) pc.emplace_back(cvRound(panel_q[i].x), cvRound(panel_q[i].y));
    const cv::Rect pr = cv::boundingRect(pc);
    cv::putText(
      img, "3", cv::Point(pr.x + pr.width / 2 - 7, pr.y + pr.height / 2 + 7),
      cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(10, 10, 10), 2, cv::LINE_AA);
  }

  if (s.blur_ksize > 1) {
    const cv::Mat k =
      cv::Mat::ones(s.blur_ksize, s.blur_ksize, CV_32F) / (s.blur_ksize * s.blur_ksize);
    cv::filter2D(img, img, -1, k);
  }
  return img;
}

/// BGR 画布 → NV12（Y 平面 + U,V 交错）。用于验证 NV12 稀疏取点路径与 BGR 路径结论一致；
/// 同时校验 UV 的"U(Cb) 在前"顺序假设 —— 顺序搞反会直接把蓝红判反。
///
/// 关键：必须用 OpenCV 自身的 `COLOR_BGR2YUV_I420` 做编码。它产出的是 **limited range**
/// （Y = (66R+129G+25B)/256 + 16，BT.601），与解码侧 `COLOR_YUV2BGR_NV12` / 本模块
/// `nv12YuvToBgr` 的 limited-range 约定一致。若图省事用 BGR2GRAY 当 Y（全范围）再配
/// limited-range 解码，色度会被 1.164 倍放大 —— 红通道直接冲到 255，被削顶规则误剔除，
/// 于是合成用例出现"BGR 路径正常、NV12 路径全被判 UNKNOWN"的假失败（曾实际踩到）。
cv::Mat toNv12(const cv::Mat & bgr)
{
  const int w = bgr.cols, h = bgr.rows;
  cv::Mat i420;
  cv::cvtColor(bgr, i420, cv::COLOR_BGR2YUV_I420);  // Y(h) + U(h/4) + V(h/4)，均 limited range
  cv::Mat nv12(h * 3 / 2, w, CV_8UC1);
  i420.rowRange(0, h).copyTo(nv12.rowRange(0, h));

  const uchar * up = i420.ptr<uchar>(h);
  const uchar * vp = i420.ptr<uchar>(h + h / 4);
  const int uw = w / 2;
  for (int y = 0; y < h / 2; ++y) {
    uchar * uv = nv12.ptr<uchar>(h + y);
    for (int x = 0; x < uw; ++x) {
      uv[x * 2] = up[y * uw + x];      // U (Cb) 在前
      uv[x * 2 + 1] = vp[y * uw + x];  // V (Cr) 在后
    }
  }
  return nv12;
}

void axisRect(cv::Point2f pts[4], float x, float y, float w, float h)
{
  pts[0] = {x, y};
  pts[1] = {x + w, y};
  pts[2] = {x + w, y + h};
  pts[3] = {x, y + h};
}

void rotatedRect(cv::Point2f pts[4], float cx, float cy, float w, float h, double deg)
{
  const double r = deg * CV_PI / 180.0;
  const double c = std::cos(r), s = std::sin(r);
  const float hw = w / 2, hh = h / 2;
  const cv::Point2f local[4] = {{-hw, -hh}, {hw, -hh}, {hw, hh}, {-hw, hh}};
  for (int i = 0; i < 4; ++i) {
    pts[i] = cv::Point2f(
      static_cast<float>(cx + local[i].x * c - local[i].y * s),
      static_cast<float>(cy + local[i].x * s + local[i].y * c));
  }
}

/// 轻微透视畸变（模拟侧视/非正对）
void perspectiveRect(cv::Point2f pts[4], float cx, float cy, float w, float h)
{
  pts[0] = {cx - w / 2 + 10, cy - h / 2 + 4};
  pts[1] = {cx + w / 2, cy - h / 2 - 6};
  pts[2] = {cx + w / 2 - 4, cy + h / 2 + 3};
  pts[3] = {cx - w / 2, cy + h / 2 - 2};
}

struct Case
{
  std::string name;
  SynthSpec spec;
  bool exp_valid;
  int exp_color;  // exp_valid=false 时忽略
};

std::string colorName(int c) { return c == kColorBlue ? "blue" : (c == kColorRed ? "red" : "?"); }

}  // namespace

int main()
{
  const bpu::CvColorParams params;  // 全部取默认值（与 yaml 默认一致）
  std::vector<Case> cases;

  auto add = [&](const char * name, const SynthSpec & spec, bool exp_valid, int exp_color) {
    cases.push_back({name, spec, exp_valid, exp_color});
  };

  // ---- 基准：蓝 / 红 轴对齐（板 160x56）----
  {
    SynthSpec s;
    axisRect(s.pts, 80, 92, 160, 56);
    s.bar = kBarBlue;
    add("blue_axis", s, true, kColorBlue);
    s.bar = kBarRed;
    add("red_axis", s, true, kColorRed);
  }

  // ---- 旋转 / 透视 ----
  {
    SynthSpec s;
    rotatedRect(s.pts, 160, 120, 160, 56, 30.0);
    s.bar = kBarBlue;
    add("blue_rot30", s, true, kColorBlue);

    SynthSpec t;
    rotatedRect(t.pts, 160, 120, 150, 52, -42.0);
    t.bar = kBarRed;
    add("red_rot-42", t, true, kColorRed);

    SynthSpec u;
    perspectiveRect(u.pts, 160, 120, 160, 56);
    u.bar = kBarRed;
    add("red_perspective", u, true, kColorRed);
  }

  // ---- 过曝削顶（现场主因）：核心削顶但外缘仍有彩色 halo ----
  {
    SynthSpec s;
    axisRect(s.pts, 80, 92, 160, 56);
    s.bar = kBarBlue;
    s.edge_frac = 0.20;
    add("blue_core_clipped", s, true, kColorBlue);

    SynthSpec t;
    axisRect(t.pts, 80, 92, 160, 56);
    t.bar = kBarRed;
    t.edge_frac = 0.12;
    add("red_core_clipped", t, true, kColorRed);
  }

  // ---- 完全削顶（全白）：必须 UNKNOWN，绝不猜 ----
  {
    SynthSpec s;
    axisRect(s.pts, 80, 92, 160, 56);
    s.bar = kBarBlue;
    s.edge_frac = 0.0;
    add("fully_clipped_unknown", s, false, -1);

    SynthSpec t;
    axisRect(t.pts, 80, 92, 160, 56);
    t.color_left = false;
    t.color_right = false;
    add("no_bars_unknown", t, false, -1);
  }

  // ---- 运动模糊 ----
  {
    SynthSpec s;
    axisRect(s.pts, 80, 92, 160, 56);
    s.bar = kBarBlue;
    s.blur_ksize = 15;
    add("blue_blur15", s, true, kColorBlue);

    SynthSpec t;
    axisRect(t.pts, 80, 92, 160, 56);
    t.bar = kBarRed;
    t.blur_ksize = 21;
    add("red_blur21", t, true, kColorRed);
  }

  // ---- 白平衡偏移：灯条被洗淡，但色相仍在蓝/红域 ----
  {
    SynthSpec s;
    axisRect(s.pts, 80, 92, 160, 56);
    s.bar = kBarBlueWashed;
    add("blue_washed_out", s, true, kColorBlue);
  }

  // ---- 单侧灯条不发光（另一侧为白）：不应影响判色 ----
  {
    SynthSpec s;
    axisRect(s.pts, 80, 92, 160, 56);
    s.bar = kBarBlue;
    s.color_right = false;
    add("blue_left_only", s, true, kColorBlue);

    SynthSpec t;
    axisRect(t.pts, 80, 92, 160, 56);
    t.bar = kBarRed;
    t.color_left = false;
    add("red_right_only", t, true, kColorRed);
  }

  // ---- 干扰色：绿色灯条（例如场边绿光/误检）→ 必须 UNKNOWN ----
  {
    SynthSpec s;
    axisRect(s.pts, 80, 92, 160, 56);
    s.bar = kBarGreen;
    add("green_unknown", s, false, -1);
  }

  // ---- 目标过小（远距离）：板高 8px < min_box_h=10 → UNKNOWN ----
  {
    SynthSpec s;
    axisRect(s.pts, 140, 110, 24, 8);
    s.bar = kBarBlue;
    add("tiny_target_unknown", s, false, -1);
  }

  // ---- 小目标边界（板高 12px ≥ min_box_h）：应仍能判色 ----
  {
    SynthSpec s;
    axisRect(s.pts, 140, 108, 30, 14);
    s.bar = kBarRed;
    add("small_target_ok", s, true, kColorRed);
  }

  // ---- 逐用例执行 ----
  fmt::print(
    "armor_color_cv_test: params(strip_frac={:.2f} inset={:.2f} max_v={} min_s={} "
    "min_box_h={} min_valid_px={} min_valid_frac={:.2f} min_vote_margin={:.2f})\n\n",
    params.strip_frac, params.inset_frac, params.max_value, params.min_sat, params.min_box_h,
    params.min_valid_px, params.min_valid_frac, params.min_vote_margin);
  fmt::print(
    "{:<24} {:<7} {:<7} {:<7} {:<5} {:<6} {:<7} {:<6} {:<6} {}\n", "case", "exp", "got", "result",
    "nv12", "valid", "px", "red", "blue", "margin");
  fmt::print("{:-<104}\n", "");

  int failures = 0;
  int nv12_mismatch = 0;
  for (const Case & c : cases) {
    const cv::Mat img = renderSynth(c.spec);
    const bpu::CvColorVote v = bpu::voteArmorColorBgr(img, c.spec.pts, params);
    // 同一张图走 NV12 稀疏取点路径（含 UV 顺序校验）：结论必须与 BGR 路径一致
    const bpu::CvColorVote vn = bpu::voteArmorColorNv12(toNv12(img), c.spec.pts, params);
    const bool nv_ok = (vn.valid == v.valid) && (!v.valid || vn.color == v.color);
    if (!nv_ok) {
      ++nv12_mismatch;
      fmt::print(
        "  [DIFF] {:<22} bgr(valid={} color={} px={} red={} blue={} m={:+.3f}) "
        "nv12(valid={} color={} px={} red={} blue={} m={:+.3f})\n",
        c.name, v.valid ? 1 : 0, colorName(v.color), v.n_valid, v.n_red, v.n_blue, v.margin,
        vn.valid ? 1 : 0, colorName(vn.color), vn.n_valid, vn.n_red, vn.n_blue, vn.margin);
    }

    const std::string exp = c.exp_valid ? colorName(c.exp_color) : "unknown";
    const std::string got = v.valid ? colorName(v.color) : "unknown";
    const bool ok = (v.valid == c.exp_valid) && (!c.exp_valid || v.color == c.exp_color);
    if (!ok) ++failures;
    if (!nv_ok) ++failures;
    fmt::print(
      "{:<24} {:<7} {:<7} {:<7} {:<5} {:<6} {:<7} {:<6} {:<6} {:+.3f}\n", c.name, exp, got,
      ok ? "PASS" : "FAIL", nv_ok ? "ok" : "DIFF", v.valid ? 1 : 0, v.n_valid, v.n_red, v.n_blue,
      v.margin);
  }

  fmt::print(
    "\n共 {} 用例，失败 {} 个（其中 NV12 路径与 BGR 路径结论不一致 {} 个）\n", cases.size(),
    failures, nv12_mismatch);
  if (failures == 0) fmt::print("ALL PASS\n");
  return failures;
}
