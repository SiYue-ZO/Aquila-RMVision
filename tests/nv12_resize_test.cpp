// NV12 letterbox 重采样：与 cv::resize 现状实现对拍 + 各写法微基准。
//
// 用法：
//   ./nv12_resize_test            # 正确性：候选实现 vs 现状（cv::resize 写子矩阵）
//   ./nv12_resize_test --bench    # 微基准：Y / UV 分解的各写法耗时
//
// 背景见 docs/pitfalls/runtime_constraints.md：通用 letterbox 的 432k 采样点
// 在 A55 上实测 ~9 ms（应用内），而这条链的内存下界只有 0.5~0.9 ms。本工具用来
// ① 找出"换写法就能省"的部分（连续 dst / INTER_AREA / 两级 / UV 拆通道）
// ② 验证自写定点实现与 cv::resize 的逐像素差（约定 ≤±1 LSB）。
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <random>
#include <string>

#include <opencv2/opencv.hpp>

#include "nv12_resize.hpp"

namespace
{
/// 与探测器通用 letterbox 分支同一套几何（bpu_detector.cpp:426-441）
struct Geo
{
  int src_w = 0, src_h = 0;  // 源 NV12 尺寸（Y 域）
  int dst_w = 0, dst_h = 0;  // 目标画布（模型输入尺寸）
  int out_w = 0, out_h = 0;  // 内容区尺寸（偶数）
  int pad_x = 0, pad_y = 0;

  static Geo make(int src_w, int src_h, int dst_w, int dst_h)
  {
    Geo g;
    g.src_w = src_w;
    g.src_h = src_h;
    g.dst_w = dst_w;
    g.dst_h = dst_h;
    const double scale =
      std::min(static_cast<double>(dst_h) / src_h, static_cast<double>(dst_w) / src_w);
    g.out_w = std::min(static_cast<int>(std::lround(src_w * scale)), dst_w) & ~1;
    g.out_h = std::min(static_cast<int>(std::lround(src_h * scale)), dst_h) & ~1;
    g.pad_x = (dst_w - g.out_w) / 2;
    g.pad_y = (dst_h - g.out_h) / 2;
    return g;
  }
};

/// 合成 NV12：左半渐变、右半棋盘、叠加轻微噪声；UV 用与 Y 无关的色度图案
cv::Mat makeSyntheticNv12(int w, int h)
{
  cv::Mat nv12(h * 3 / 2, w, CV_8UC1);
  std::mt19937 rng(42);
  std::uniform_int_distribution<int> noise(0, 12);
  for (int y = 0; y < h; ++y) {
    uint8_t * row = nv12.ptr<uint8_t>(y);
    for (int x = 0; x < w; ++x) {
      int v;
      if (x < w / 2)
        v = (x * 255) / (w / 2) / 2 + (y * 255) / h / 2 + 32;
      else
        v = ((x / 16 + y / 16) % 2) ? 224 : 40;
      row[x] = static_cast<uint8_t>(std::clamp(v + noise(rng), 0, 255));
    }
  }
  const int uw = w / 2, uh = h / 2;
  for (int y = 0; y < uh; ++y) {
    uint8_t * row = nv12.ptr<uint8_t>(h + y);
    for (int x = 0; x < uw; ++x) {
      const int u = (x * 255) / uw;
      const int v = ((x / 8 + y / 8) % 2) ? 200 : 60;
      row[2 * x] = static_cast<uint8_t>(std::clamp(u + noise(rng), 0, 255));
      row[2 * x + 1] = static_cast<uint8_t>(std::clamp(v + noise(rng), 0, 255));
    }
  }
  return nv12;
}

void fillPad(cv::Mat & canvas)
{
  const int dst_w = canvas.cols, dst_h = canvas.rows * 2 / 3;
  std::fill(
    canvas.ptr<uint8_t>(0), canvas.ptr<uint8_t>(0) + static_cast<size_t>(dst_w) * dst_h, 124);
  std::fill(
    canvas.ptr<uint8_t>(dst_h), canvas.ptr<uint8_t>(0) + static_cast<size_t>(dst_w) * canvas.rows,
    128);
}

/// 现状实现（bpu_detector.cpp 通用 letterbox 分支）：cv::resize 写带 pad 的子矩阵
void opencvSubmatrix(const cv::Mat & src, const Geo & g, cv::Mat & canvas)
{
  fillPad(canvas);
  uint8_t * y_plane = canvas.ptr<uint8_t>(0);
  uint8_t * uv_plane = y_plane + static_cast<size_t>(g.dst_w) * g.dst_h;
  cv::Mat src_y(g.src_h, g.src_w, CV_8UC1, const_cast<uint8_t *>(src.ptr<uint8_t>(0)));
  cv::Mat dst_y(g.dst_h, g.dst_w, CV_8UC1, y_plane);
  cv::resize(
    src_y, dst_y(cv::Rect(g.pad_x, g.pad_y, g.out_w, g.out_h)), cv::Size(g.out_w, g.out_h), 0, 0,
    cv::INTER_LINEAR);
  cv::Mat src_uv(
    g.src_h / 2, g.src_w / 2, CV_8UC2, const_cast<uint8_t *>(src.ptr<uint8_t>(g.src_h)));
  cv::Mat dst_uv(g.dst_h / 2, g.dst_w / 2, CV_8UC2, uv_plane);
  cv::resize(
    src_uv, dst_uv(cv::Rect(g.pad_x / 2, g.pad_y / 2, g.out_w / 2, g.out_h / 2)),
    cv::Size(g.out_w / 2, g.out_h / 2), 0, 0, cv::INTER_LINEAR);
}

/// 自写定点的系数表（生产里建一次复用；bench 只计 resize 本身）
struct SelfTables
{
  bpu::ResizeTables y, uv;
  explicit SelfTables(const Geo & g)
  : y(g.src_w, g.src_h, g.out_w, g.out_h, 1),
    uv(g.src_w / 2, g.src_h / 2, g.out_w / 2, g.out_h / 2, 2)
  {
  }
};

struct SelfPlanes
{
  bpu::ResizePlane y, uv;
  explicit SelfPlanes(const cv::Mat & src, const Geo & g, cv::Mat & canvas)
  {
    uint8_t * uv_plane = canvas.ptr<uint8_t>(0) + static_cast<size_t>(g.dst_w) * g.dst_h;
    y.src = src.ptr<uint8_t>(0);
    y.src_w = g.src_w;
    y.src_h = g.src_h;
    y.src_stride = g.src_w;
    y.dst = canvas.ptr<uint8_t>(0);
    y.dst_stride = g.dst_w;
    y.off_x = g.pad_x;
    y.off_y = g.pad_y;
    y.out_w = g.out_w;
    y.out_h = g.out_h;
    uv = y;  // UV：cn=2 的交织对，按「分通道空间插值」处理（与 cv::resize 的 CV_8UC2 同语义）
    uv.src = src.ptr<uint8_t>(g.src_h);
    uv.src_w = g.src_w / 2;
    uv.src_h = g.src_h / 2;
    uv.cn = 2;
    uv.dst = uv_plane;
    uv.off_x = g.pad_x / 2;
    uv.off_y = g.pad_y / 2;
    uv.out_w = g.out_w / 2;
    uv.out_h = g.out_h / 2;
  }
};

void selfResize(
  const cv::Mat & src, const Geo & g, const SelfTables & t, cv::Mat & canvas, bool neon)
{
  fillPad(canvas);
  const SelfPlanes p(src, g, canvas);
  if (neon) {
    bpu::resize_bilinear_neon(p.y, t.y);
    bpu::resize_bilinear_neon(p.uv, t.uv);
  } else {
    bpu::resize_bilinear_scalar(p.y, t.y);
    bpu::resize_bilinear_scalar(p.uv, t.uv);
  }
}

/// 候选：cv::resize 写入连续目标（排除"非连续子矩阵"这一嫌疑；散射写回不计入）
void opencvContiguous(const cv::Mat & src, const Geo & g, cv::Mat & canvas)
{
  (void)canvas;
  cv::Mat tmp_y(g.out_h, g.out_w, CV_8UC1), tmp_uv(g.out_h / 2, g.out_w / 2, CV_8UC2);
  cv::Mat src_y(g.src_h, g.src_w, CV_8UC1, const_cast<uint8_t *>(src.ptr<uint8_t>(0)));
  cv::resize(src_y, tmp_y, cv::Size(g.out_w, g.out_h), 0, 0, cv::INTER_LINEAR);
  cv::Mat src_uv(
    g.src_h / 2, g.src_w / 2, CV_8UC2, const_cast<uint8_t *>(src.ptr<uint8_t>(g.src_h)));
  cv::resize(src_uv, tmp_uv, cv::Size(g.out_w / 2, g.out_h / 2), 0, 0, cv::INTER_LINEAR);
}

/// 候选：INTER_AREA（下采样质量更好，但通常更慢）
void opencvArea(const cv::Mat & src, const Geo & g, cv::Mat & canvas)
{
  fillPad(canvas);
  uint8_t * y_plane = canvas.ptr<uint8_t>(0);
  uint8_t * uv_plane = y_plane + static_cast<size_t>(g.dst_w) * g.dst_h;
  cv::Mat src_y(g.src_h, g.src_w, CV_8UC1, const_cast<uint8_t *>(src.ptr<uint8_t>(0)));
  cv::Mat dst_y(g.dst_h, g.dst_w, CV_8UC1, y_plane);
  cv::resize(
    src_y, dst_y(cv::Rect(g.pad_x, g.pad_y, g.out_w, g.out_h)), cv::Size(g.out_w, g.out_h), 0, 0,
    cv::INTER_AREA);
  cv::Mat src_uv(
    g.src_h / 2, g.src_w / 2, CV_8UC2, const_cast<uint8_t *>(src.ptr<uint8_t>(g.src_h)));
  cv::Mat dst_uv(g.dst_h / 2, g.dst_w / 2, CV_8UC2, uv_plane);
  cv::resize(
    src_uv, dst_uv(cv::Rect(g.pad_x / 2, g.pad_y / 2, g.out_w / 2, g.out_h / 2)),
    cv::Size(g.out_w / 2, g.out_h / 2), 0, 0, cv::INTER_AREA);
}

/// 候选：两级（整数 1/2 先降，再小幅缩放）
void opencvTwoStage(const cv::Mat & src, const Geo & g, cv::Mat & canvas)
{
  fillPad(canvas);
  uint8_t * y_plane = canvas.ptr<uint8_t>(0);
  uint8_t * uv_plane = y_plane + static_cast<size_t>(g.dst_w) * g.dst_h;
  cv::Mat src_y(g.src_h, g.src_w, CV_8UC1, const_cast<uint8_t *>(src.ptr<uint8_t>(0)));
  cv::Mat half_y(g.src_h / 2, g.src_w / 2, CV_8UC1);
  cv::resize(src_y, half_y, half_y.size(), 0, 0, cv::INTER_AREA);
  cv::Mat dst_y(g.dst_h, g.dst_w, CV_8UC1, y_plane);
  cv::resize(
    half_y, dst_y(cv::Rect(g.pad_x, g.pad_y, g.out_w, g.out_h)), cv::Size(g.out_w, g.out_h), 0, 0,
    cv::INTER_LINEAR);
  cv::Mat src_uv(
    g.src_h / 2, g.src_w / 2, CV_8UC2, const_cast<uint8_t *>(src.ptr<uint8_t>(g.src_h)));
  cv::Mat half_uv(g.src_h / 4, g.src_w / 4, CV_8UC2);
  cv::resize(src_uv, half_uv, half_uv.size(), 0, 0, cv::INTER_AREA);
  cv::Mat dst_uv(g.dst_h / 2, g.dst_w / 2, CV_8UC2, uv_plane);
  cv::resize(
    half_uv, dst_uv(cv::Rect(g.pad_x / 2, g.pad_y / 2, g.out_w / 2, g.out_h / 2)),
    cv::Size(g.out_w / 2, g.out_h / 2), 0, 0, cv::INTER_LINEAR);
}

/// 候选：UV 拆成两个单通道平面（诊断 CV_8UC2 是否拖慢）
void opencvUvSplit(const cv::Mat & src, const Geo & g, cv::Mat & canvas)
{
  fillPad(canvas);
  uint8_t * y_plane = canvas.ptr<uint8_t>(0);
  cv::Mat src_y(g.src_h, g.src_w, CV_8UC1, const_cast<uint8_t *>(src.ptr<uint8_t>(0)));
  cv::Mat dst_y(g.dst_h, g.dst_w, CV_8UC1, y_plane);
  cv::resize(
    src_y, dst_y(cv::Rect(g.pad_x, g.pad_y, g.out_w, g.out_h)), cv::Size(g.out_w, g.out_h), 0, 0,
    cv::INTER_LINEAR);
  cv::Mat src_uv(
    g.src_h / 2, g.src_w / 2, CV_8UC2, const_cast<uint8_t *>(src.ptr<uint8_t>(g.src_h)));
  cv::Mat src_u, src_v;                       // 去交织（成本计入本变体）
  cv::extractChannel(src_uv, src_u, 0);
  cv::extractChannel(src_uv, src_v, 1);
  cv::Mat out_u(g.out_h / 2, g.out_w / 2, CV_8UC1), out_v(g.out_h / 2, g.out_w / 2, CV_8UC1);
  cv::resize(src_u, out_u, out_u.size(), 0, 0, cv::INTER_LINEAR);
  cv::resize(src_v, out_v, out_v.size(), 0, 0, cv::INTER_LINEAR);
}

struct DiffStats
{
  int max = 0;
  double sum = 0;
  size_t n = 0;
  size_t over1 = 0;
};

/// 只比较内容区（Y 与 UV），并按"是否靠近边界"分两组，便于定位半像素/钳制差异
void diffContent(
  const cv::Mat & a, const cv::Mat & b, const Geo & g, DiffStats & inner, DiffStats & border)
{
  const auto acc = [](const uint8_t x, const uint8_t y, DiffStats & s) {
    const int d = std::abs(static_cast<int>(x) - static_cast<int>(y));
    s.max = std::max(s.max, d);
    s.sum += d;
    ++s.n;
    if (d > 1) ++s.over1;
  };
  for (int y = 0; y < g.out_h; ++y) {
    const uint8_t * ra = a.ptr<uint8_t>(g.pad_y + y);
    const uint8_t * rb = b.ptr<uint8_t>(g.pad_y + y);
    for (int x = 0; x < g.out_w; ++x) {
      const bool edge = (x < 2 || x >= g.out_w - 2 || y < 2 || y >= g.out_h - 2);
      acc(ra[g.pad_x + x], rb[g.pad_x + x], edge ? border : inner);
    }
  }
  const int uv_off = g.dst_h + g.pad_y / 2;
  for (int y = 0; y < g.out_h / 2; ++y) {
    const uint8_t * ra = a.ptr<uint8_t>(uv_off + y);
    const uint8_t * rb = b.ptr<uint8_t>(uv_off + y);
    for (int x = 0; x < g.out_w; ++x) {
      const bool edge = (x < 2 || x >= g.out_w - 2 || y < 2 || y >= g.out_h / 2 - 2);
      acc(ra[g.pad_x + x], rb[g.pad_x + x], edge ? border : inner);
    }
  }
}

template<typename Fn>
double timeIt(Fn && fn, int iters)
{
  for (int i = 0; i < 3; ++i) fn();  // 预热
  const auto t0 = std::chrono::steady_clock::now();
  for (int i = 0; i < iters; ++i) fn();
  const auto t1 = std::chrono::steady_clock::now();
  return std::chrono::duration<double, std::milli>(t1 - t0).count() / iters;
}

bool checkGeometry(const Geo & g, const char * tag, bool neon)
{
  const cv::Mat src = makeSyntheticNv12(g.src_w, g.src_h);
  cv::Mat ref(g.dst_h * 3 / 2, g.dst_w, CV_8UC1);
  cv::Mat cand(g.dst_h * 3 / 2, g.dst_w, CV_8UC1);
  opencvSubmatrix(src, g, ref);
  const SelfTables tables(g);
  selfResize(src, g, tables, cand, neon);

  DiffStats inner{}, border{};
  diffContent(ref, cand, g, inner, border);
  // 分平面统计：先定位是 Y 还是 UV
  {
    DiffStats yi{}, yb{}, ui{}, ub{};
    for (int y = 0; y < g.out_h; ++y) {
      const uint8_t * ra = ref.ptr<uint8_t>(g.pad_y + y);
      const uint8_t * rb = cand.ptr<uint8_t>(g.pad_y + y);
      for (int x = 0; x < g.out_w; ++x) {
        const int d = std::abs(int(ra[g.pad_x + x]) - int(rb[g.pad_x + x]));
        yi.max = std::max(yi.max, d); yi.sum += d; ++yi.n;
      }
    }
    const int uv_off = g.dst_h + g.pad_y / 2;
    for (int y = 0; y < g.out_h / 2; ++y) {
      const uint8_t * ra = ref.ptr<uint8_t>(uv_off + y);
      const uint8_t * rb = cand.ptr<uint8_t>(uv_off + y);
      for (int x = 0; x < g.out_w; ++x) {
        const int d = std::abs(int(ra[g.pad_x + x]) - int(rb[g.pad_x + x]));
        ui.max = std::max(ui.max, d); ui.sum += d; ++ui.n;
      }
    }
    // 抽样打印前 6 列，直接看数值走向
    std::printf("     Y  max=%d mean=%.3f | UV max=%d mean=%.3f\n", yi.max,
                yi.sum / double(yi.n), ui.max, ui.sum / double(ui.n));
    std::printf("     样本(oY=240): ");
    for (int x = 0; x < 6; ++x)
      std::printf("%d/%d ", ref.ptr<uint8_t>(g.pad_y + 240)[g.pad_x + x],
                  cand.ptr<uint8_t>(g.pad_y + 240)[g.pad_x + x]);
    std::printf(" (ref/mine)\n");
    (void)yb; (void)ub;
  }
  // pad 区必须原样（124/128）
  const int dst_h = g.dst_h;
  bool pad_ok = true;
  for (int y = 0; y < dst_h && pad_ok; ++y)
    for (int x = 0; x < g.pad_x; ++x)
      if (ref.ptr<uint8_t>(y)[x] != cand.ptr<uint8_t>(y)[x]) pad_ok = false;

  std::printf(
    "[%s] %-10s %dx%d → 内容 %dx%d@(%d,%d)：内部 max=%d mean=%.4f over1=%zu/%zu | 边界 max=%d "
    "mean=%.4f | pad=%s\n",
    neon ? "1" : "2", tag, g.src_w, g.src_h, g.out_w, g.out_h, g.pad_x, g.pad_y, inner.max,
    inner.n ? inner.sum / static_cast<double>(inner.n) : 0.0, inner.over1, inner.n, border.max,
    border.n ? border.sum / static_cast<double>(border.n) : 0.0, pad_ok ? "ok" : "BAD");
  return (inner.max <= 1 && inner.over1 == 0 && pad_ok);
}
}  // namespace

int main(int argc, char ** argv)
{
  const bool bench = argc > 1 && std::string(argv[1]) == "--bench";
  // --single-thread：与应用里一致（standard_rdk 全局 cv::setNumThreads(1)）。
  // 不设时工具用 OpenCV 默认线程数，会让 cv::resize 看起来比应用里快得多 —— 比较必须同口径。
  for (int i = 1; i < argc; ++i)
    if (std::string(argv[i]) == "--single-thread") cv::setNumThreads(1);
  const Geo g_prod = Geo::make(1280, 1024, 640, 480);  // 现役：相机全尺寸 → 模型输入
  const Geo g_raw = Geo::make(640, 512, 640, 480);     // RAW 半分辨率支路（scale 0.9375）

  std::printf("== 正确性：自写定点 vs cv::resize(INTER_LINEAR) 现状实现 ==\n");
  std::printf("   （约定 ≤±1 LSB；内部与边界分开统计，便于定位半像素/钳制差异）\n");
  bool ok = true;
  ok &= checkGeometry(g_prod, "现役几何", false);
  ok &= checkGeometry(g_raw, "RAW 支路", false);
  ok &= checkGeometry(g_prod, "现役几何", true);
  ok &= checkGeometry(g_raw, "RAW 支路", true);
  std::printf("正确性：%s\n", ok ? "PASS" : "FAIL");

  if (bench) {
    std::printf("\n== 微基准（1280x1024 → 640x480 画布，内容 600x480@(20,0)）==\n");
    const cv::Mat src = makeSyntheticNv12(g_prod.src_w, g_prod.src_h);
    cv::Mat canvas(g_prod.dst_h * 3 / 2, g_prod.dst_w, CV_8UC1);
    const SelfTables tables(g_prod);
    const SelfPlanes planes(src, g_prod, canvas);
    const int kIters = 60;

    struct Variant
    {
      const char * name;
      void (*fn)(const cv::Mat &, const Geo &, cv::Mat &);
    };
    const Variant variants[] = {
      {"cv::resize 子矩阵(现状)", opencvSubmatrix},
      {"cv::resize 连续目标", opencvContiguous},
      {"INTER_AREA 子矩阵", opencvArea},
      {"两级(先 1/2)", opencvTwoStage},
      {"UV 拆单通道", opencvUvSplit},
    };
    for (const auto & v : variants)
      std::printf("  %-24s %6.2f ms\n", v.name, timeIt([&] { v.fn(src, g_prod, canvas); }, kIters));

    std::printf("-- 自写定点（Y / UV 分解）--\n");
    std::printf(
      "  %-24s %6.2f ms\n", "标量定点 合计",
      timeIt([&] { selfResize(src, g_prod, tables, canvas, false); }, kIters));
    std::printf(
      "  %-24s %6.2f ms\n", "  └ Y only",
      timeIt([&] { bpu::resize_bilinear_scalar(planes.y, tables.y); }, kIters));
    std::printf(
      "  %-24s %6.2f ms\n", "  └ UV only",
      timeIt([&] { bpu::resize_bilinear_scalar(planes.uv, tables.uv); }, kIters));
    const double neon_ms = timeIt([&] { selfResize(src, g_prod, tables, canvas, true); }, kIters);
    std::printf(
      "  %-24s %6.2f ms%s\n", "NEON 合计", neon_ms,
      argc > 2 && std::string(argv[2]) == "--neon-implemented" ? "" :
                                                               "   (S1 未实现时 = 标量回退)");
  }
  return ok ? 0 : 1;
}
