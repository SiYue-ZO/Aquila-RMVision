#include "tasks/auto_aim/armor_corner_refiner.hpp"

#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <string>
#include <vector>

namespace
{

using auto_aim::Armor;
using auto_aim::ArmorCornerRefiner;

[[noreturn]] void fail(const std::string & message)
{
  std::cerr << "FAIL: " << message << '\n';
  std::exit(1);
}

void expect(bool condition, const std::string & message)
{
  if (!condition) fail(message);
}

bool samePoints(const std::vector<cv::Point2f> & lhs, const std::vector<cv::Point2f> & rhs)
{
  if (lhs.size() != rhs.size()) return false;
  const auto same_scalar = [](float a, float b) {
    return a == b || (std::isnan(a) && std::isnan(b));
  };
  for (size_t i = 0; i < lhs.size(); ++i) {
    if (!same_scalar(lhs[i].x, rhs[i].x) || !same_scalar(lhs[i].y, rhs[i].y)) return false;
  }
  return true;
}

Armor makeArmor(const std::vector<cv::Point2f> & points)
{
  return Armor(0, 0.9F, cv::boundingRect(points), points);
}

cv::Mat makeDoubleLightbarImage()
{
  cv::Mat image(120, 220, CV_8UC3, cv::Scalar(0, 0, 0));
  cv::rectangle(image, cv::Rect(49, 30, 7, 41), cv::Scalar(255, 255, 255), cv::FILLED);
  cv::rectangle(image, cv::Rect(149, 30, 7, 41), cv::Scalar(255, 255, 255), cv::FILLED);
  return image;
}

void testSuccessAndPointOrder(const ArmorCornerRefiner & refiner)
{
  auto image = makeDoubleLightbarImage();
  Armor armor = makeArmor({{52, 28}, {152, 28}, {152, 72}, {52, 72}});
  const auto before = armor.points;
  const auto result = refiner.refine(armor, image);

  expect(result.success, "double light bars should refine successfully");
  expect(result.mean_shift_px > 0.0, "successful refinement should report displacement");
  expect(armor.points[0].x < armor.points[1].x, "top points must remain left-to-right");
  expect(armor.points[3].x < armor.points[2].x, "bottom points must remain left-to-right");
  expect(armor.points[0].y <= armor.points[3].y, "left points must remain top-to-bottom");
  expect(armor.points[1].y <= armor.points[2].y, "right points must remain top-to-bottom");
  expect(!samePoints(before, armor.points), "successful refinement must replace network points");
}

void testScaleAwareMatchTolerance(const ArmorCornerRefiner & refiner)
{
  auto image = makeDoubleLightbarImage();
  Armor armor = makeArmor({{52, 25}, {152, 25}, {152, 75}, {52, 75}});
  const auto result = refiner.refine(armor, image);
  expect(result.success, "large armor should use a scale-aware endpoint tolerance");
}

void expectFallbackUnchanged(
  const ArmorCornerRefiner & refiner, const cv::Mat & image, Armor armor,
  const std::string & scenario)
{
  const auto before = armor.points;
  const auto result = refiner.refine(armor, image);
  expect(!result.success, scenario + " should fail safely");
  expect(samePoints(before, armor.points), scenario + " must preserve every input corner");
}

void testFailureCases(const ArmorCornerRefiner & refiner)
{
  const std::vector<cv::Point2f> points = {{52, 28}, {152, 28}, {152, 72}, {52, 72}};

  cv::Mat one_bar(120, 220, CV_8UC3, cv::Scalar(0, 0, 0));
  cv::rectangle(one_bar, cv::Rect(49, 30, 7, 41), cv::Scalar(255, 255, 255), cv::FILLED);
  expectFallbackUnchanged(refiner, one_bar, makeArmor(points), "single light bar");

  cv::Mat low_noise(120, 220, CV_8UC3);
  cv::randu(low_noise, cv::Scalar(0, 0, 0), cv::Scalar(120, 120, 120));
  expectFallbackUnchanged(refiner, low_noise, makeArmor(points), "sub-threshold noise");

  cv::Mat empty(120, 220, CV_8UC3, cv::Scalar(0, 0, 0));
  expectFallbackUnchanged(refiner, empty, makeArmor(points), "no contour");

  Armor out_of_bounds = makeArmor({{-8, 28}, {92, 28}, {92, 72}, {-8, 72}});
  expectFallbackUnchanged(refiner, empty, out_of_bounds, "out-of-bounds target");

  Armor too_small = makeArmor({{10, 10}, {16, 10}, {16, 15}, {10, 15}});
  expectFallbackUnchanged(refiner, makeDoubleLightbarImage(), too_small, "small target");

  Armor invalid = makeArmor(points);
  invalid.points[0].x = std::numeric_limits<float>::quiet_NaN();
  expectFallbackUnchanged(refiner, makeDoubleLightbarImage(), invalid, "invalid corner");
}

void testRoiInterfaceMatchesFullFrame(const ArmorCornerRefiner & refiner)
{
  auto image = makeDoubleLightbarImage();
  Armor full = makeArmor({{52, 28}, {152, 28}, {152, 72}, {52, 72}});
  Armor cropped = full;
  const cv::Rect roi = refiner.sourceRoi(cropped, image.size());

  const auto full_result = refiner.refine(full, image);
  const auto roi_result = refiner.refine(
    cropped, image(roi), cv::Point2f(static_cast<float>(roi.x), static_cast<float>(roi.y)));
  expect(full_result.success && roi_result.success, "both refiner entry points should succeed");
  expect(samePoints(full.points, cropped.points), "ROI and full-frame entry points must agree");
}

}  // namespace

/// ── 性能基准（--bench）────────────────────────────────────────────────────────
/// 目的：把"一次尝试 2~3 ms"拆开，看成本是否由 ROI 面积主导、各区段占比多少。
/// ⚠ 必须先 cv::setNumThreads(1)：应用里全局单线程（小 ROI 操作付不起线程池唤醒开销），
///   否则这里的数字会比板端应用快得多（参见 docs/pitfalls/runtime_constraints.md）。
namespace bench
{
/// 合成一张"装甲板 + 杂乱背景"的灰度图：两块亮灯条 + 若干杂散亮斑（制造回退路径）
cv::Mat makeScene(int w, int h, int bar_w, int bar_h, int clutter)
{
  cv::Mat scene(h, w, CV_8UC1, cv::Scalar(18));
  cv::rectangle(scene, cv::Rect(w * 3 / 10, h / 5, bar_w, bar_h), cv::Scalar(255), cv::FILLED);
  cv::rectangle(
    scene, cv::Rect(w * 7 / 10 - bar_w, h / 5, bar_w, bar_h), cv::Scalar(255), cv::FILLED);
  // 杂散亮斑（阈值 150 会全部变成轮廓 → 走"轮廓很多"的最坏路径）
  unsigned seed = 7;
  for (int i = 0; i < clutter; ++i) {
    seed = seed * 1103515245u + 12345u;
    const int x = static_cast<int>(seed >> 16) % std::max(1, w - 20);
    seed = seed * 1103515245u + 12345u;
    const int y = static_cast<int>(seed >> 16) % std::max(1, h - 20);
    seed = seed * 1103515245u + 12345u;
    const int s = 3 + static_cast<int>((seed >> 16) % 6);
    cv::rectangle(scene, cv::Rect(x, y, s, s), cv::Scalar(220), cv::FILLED);
  }
  return scene;
}

template<typename Fn>
double timeIt(Fn && fn, int iters)
{
  for (int i = 0; i < 3; ++i) fn();
  const auto t0 = std::chrono::steady_clock::now();
  for (int i = 0; i < iters; ++i) fn();
  const auto t1 = std::chrono::steady_clock::now();
  return std::chrono::duration<double, std::milli>(t1 - t0).count() / iters;
}

void run(const ArmorCornerRefiner & refiner)
{
  cv::setNumThreads(1);
  const int iters = 40;
  std::printf(
    "\n== 角点修正成本剖析（单线程，%d 次/档）==\n"
    "   装甲(px)   ROI(px)   面积    sourceRoi  threshold  contours  minArea  合计   success\n",
    iters);

  struct Case
  {
    const char * name;
    int armor_w, armor_h, clutter;
  };
  const Case cases[] = {
    {"小(远)", 48, 28, 0},
    {"中", 120, 72, 0},
    {"大(近)", 240, 144, 0},
    {"大+杂乱", 240, 144, 40},
    {"超大+杂乱", 360, 216, 80},
  };

  for (const auto & c : cases) {
    const int w = c.armor_w * 3, h = c.armor_h * 3;
    const int bar_w = std::max(3, c.armor_w / 8), bar_h = c.armor_h;
    const cv::Mat scene = makeScene(w, h, bar_w, bar_h, c.clutter);
    // 网络给的角点故意比真实灯条偏 6~8 px（与生产一致：精修就是来纠这个偏差的）
    const cv::Point2f tl(w * 3 / 10.0F - 6, h / 5.0F - 7);
    const cv::Point2f br(w * 7 / 10.0F + 6, h / 5.0F + bar_h + 6);
    std::vector<cv::Point2f> points = {
      tl, cv::Point2f(br.x, tl.y), br, cv::Point2f(tl.x, br.y)};

    Armor armor = makeArmor(points);
    const cv::Rect roi = refiner.sourceRoi(armor, scene.size());
    if (roi.width <= 0 || roi.height <= 0) {
      std::printf("   %-10s ROI 无效，跳过\n", c.name);
      continue;
    }
    const cv::Mat gray_roi = scene(roi);  // 零拷贝视图（Y 平面路径的等价物）

    // 逐段计时：sourceRoi / 二值化 / 轮廓 / 外接矩形
    const double roi_ms = timeIt([&] { (void)refiner.sourceRoi(armor, scene.size()); }, iters);
    int success = 0;
    auto_aim::CornerRefineResult last;
    const double total_ms = timeIt(
      [&] {
        Armor a = armor;
        last = refiner.refineGray(a, gray_roi, cv::Point2f(roi.x, roi.y));
        if (last.success) ++success;
      },
      iters);

    // 取图段对比：生产路径（NV12→BGR→GRAY+threshold）vs 零拷贝 Y 平面（Y ROI + threshold）。
    // 前者=当前 BpuDetector::roi_nv12_to_bgr + ArmorCornerRefiner::binaryImage 的组合，
    // 后者=P1 改动 A 的目标形态。
    cv::Mat nv12(scene.rows * 3 / 2, scene.cols, CV_8UC1, cv::Scalar(128));
    scene.copyTo(nv12(cv::Rect(0, 0, scene.cols, scene.rows)));
    auto nv12_to_bin = [&](const cv::Rect & r_in) {
      // 与 BpuDetector::roi_nv12_to_bgr 同步（先偶对齐 ROI，再 2 次 copyTo + YUV→BGR），
      // 之后 BGR→GRAY + threshold。偶对齐是 NV12 转换的硬前提（宽/高需 2 的倍数）。
      cv::Rect r = r_in;
      r.x -= r.x % 2;
      r.y -= r.y % 2;
      r.width -= r.width % 2;
      r.height -= r.height % 2;
      cv::Mat packed(r.height * 3 / 2, r.width, CV_8UC1);
      nv12(cv::Rect(r.x, r.y, r.width, r.height)).copyTo(packed.rowRange(0, r.height));
      nv12(cv::Rect(r.x, scene.rows + r.y / 2, r.width, r.height / 2))
        .copyTo(packed.rowRange(r.height, r.height * 3 / 2));
      cv::Mat bgr, gray, bin;
      cv::cvtColor(packed, bgr, cv::COLOR_YUV2BGR_NV12);
      cv::cvtColor(bgr, gray, cv::COLOR_BGR2GRAY);
      cv::threshold(gray, bin, 150, 255, cv::THRESH_BINARY);
      return bin;
    };
    auto luma_to_bin = [&](const cv::Rect & r) {
      cv::Mat y_plane(scene.rows, scene.cols, CV_8UC1, nv12.data);
      cv::Mat bin;
      cv::threshold(y_plane(r), bin, 150, 255, cv::THRESH_BINARY);
      return bin;
    };
    const double conv_prod_ms = timeIt([&] { (void)nv12_to_bin(roi); }, iters);
    const double conv_luma_ms = timeIt([&] { (void)luma_to_bin(roi); }, iters);

    std::printf(
      "   %-10s %4dx%-4d %7d  %8.3f  %9.3f  %8.3f  %7.3f  %5.2f   %d/%d | 取图 threshold 段: "
      "生产 %.3f vs 零拷贝 %.3f ms\n",
      c.name, roi.width, roi.height, roi.area(), roi_ms, last.threshold_ms, last.contours_ms,
      last.minarea_ms, total_ms, success, iters, conv_prod_ms, conv_luma_ms);
  }
  std::printf(
    "\n  注：前四列是「灰度 ROI → 精修」本身（不含取图）；末两列是「取图+二值化」两写法对比。\n"
    "      生产端单次尝试 ≈ 生产取图 + (合计 − threshold)：后者可由本表两列相减得到。\n");

  // ── 对拍：彩色路径（NV12→BGR→GRAY）vs 零拷贝亮度路径（Y 平面）的角点必须 ≤1 px ──
  // 这是 P1 改动 A 的正确性门禁：两条路径的亮度近似相等（差在色度贡献），故二值图会略有
  // 差异；只要最终角点差 ≤1 px，就与仓库既有的精修容差口径一致（bayer_image_test [4] 组）。
  {
    const int w = 720, h = 480;
    cv::Mat gray = makeScene(w, h, 30, 150, 30);
    cv::Mat bgr;
    cv::cvtColor(gray, bgr, cv::COLOR_GRAY2BGR);
    bgr.convertTo(bgr, CV_8UC3, 1.0, 0.0);
    // 加一层色偏（让 Y 与 BGR2GRAY 真正不同，模拟真实彩色图像）
    std::vector<cv::Mat> ch;
    cv::split(bgr, ch);
    ch[0].convertTo(ch[0], CV_8UC1, 1.15);  // B
    ch[2].convertTo(ch[2], CV_8UC1, 0.80);  // R
    cv::merge(ch, bgr);

    cv::Mat nv12(h * 3 / 2, w, CV_8UC1, cv::Scalar(128));
    cv::Mat y_only;
    cv::cvtColor(bgr, y_only, cv::COLOR_BGR2GRAY);  // 真实 Y 与 BGR2GRAY 的差异由此体现
    y_only.copyTo(nv12(cv::Rect(0, 0, w, h)));

    // 点位贴近真实灯条（灯条在 x=216..246 与 474..504、y=90..240），偏差 ~5 px：
    // 这样精修会**成功**，对拍才有意义（都回退时逐点差恒为 0，是假通过）。
    const cv::Point2f tl(231, 95), br(489, 235);
    std::vector<cv::Point2f> points = {
      tl, cv::Point2f(br.x, tl.y), br, cv::Point2f(tl.x, br.y)};
    Armor armor_bgr = makeArmor(points);
    Armor armor_luma = makeArmor(points);
    const cv::Rect roi = refiner.sourceRoi(armor_bgr, {w, h});
    const cv::Rect aligned = ArmorCornerRefiner::alignedRoi(roi, {w, h});
    if (aligned.width > 0) {
      const cv::Point2f origin(aligned.x, aligned.y);
      const auto r_bgr = refiner.refine(armor_bgr, bgr(aligned), origin);
      cv::Mat luma(h, w, CV_8UC1, nv12.data);
      const auto r_luma = refiner.refineGray(armor_luma, luma(aligned), origin);
      double max_d = 0.0;
      if (r_bgr.success != r_luma.success) {
        std::printf("\n  ⚠ 两条取图路径的 success 不一致（bgr=%d luma=%d）\n", r_bgr.success,
                    r_luma.success);
      } else if (r_bgr.success) {
        for (size_t i = 0; i < armor_bgr.points.size(); ++i)
          max_d = std::max(max_d, cv::norm(armor_bgr.points[i] - armor_luma.points[i]));
      }
      std::printf(
        "\n  对拍（同一彩色帧，ROI %dx%d）：bgr=%s luma=%s，逐点最大差 %.2f px → %s\n",
        aligned.width, aligned.height, r_bgr.success ? "OK" : "fallback",
        r_luma.success ? "OK" : "fallback", max_d, max_d <= 1.0 ? "PASS(≤1px)" : "FAIL(>1px)");
      if (max_d > 1.0) std::exit(1);
    }
  }
}
}  // namespace bench

int main(int argc, char ** argv)
{
  for (int i = 1; i < argc; ++i)
    if (std::string(argv[i]) == "--bench") {
      const ArmorCornerRefiner bench_refiner(
        argc > 2 && std::string(argv[2]).rfind("--", 0) != 0 ? argv[2]
                                                            : "configs/auto_aim.yaml");
      bench::run(bench_refiner);
      return 0;
    }
  const std::string config = argc > 1 ? argv[1] : "configs/auto_aim.yaml";
  const ArmorCornerRefiner refiner(config);
  testSuccessAndPointOrder(refiner);
  testScaleAwareMatchTolerance(refiner);
  testFailureCases(refiner);
  testRoiInterfaceMatchesFullFrame(refiner);
  std::cout << "armor_corner_refiner_test: PASS\n";
  return 0;
}
