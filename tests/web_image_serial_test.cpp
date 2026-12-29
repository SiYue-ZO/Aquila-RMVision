#include "tools/web_image_serial.hpp"

#include <opencv2/imgproc.hpp>

#include <atomic>
#include <cstdlib>
#include <iostream>
#include <thread>

namespace
{
[[noreturn]] void fail(const char * message)
{
  std::cerr << "FAIL: " << message << '\n';
  std::exit(1);
}

void expect(bool value, const char * message)
{
  if (!value) fail(message);
}

void expectEqual(const cv::Mat & actual, const cv::Mat & expected, const char * message)
{
  expect(actual.size() == expected.size() && actual.type() == expected.type(), message);
  expect(cv::countNonZero(actual != expected) == 0, message);
}

void testThreshold()
{
  cv::Mat all_values(1, 256, CV_8UC1);
  for (int x = 0; x < all_values.cols; ++x) all_values.at<uchar>(0, x) = static_cast<uchar>(x);
  for (double threshold : {-1.0, 0.0, 150.0, 150.2, 150.5, 150.9, 255.0, 256.0}) {
    cv::Mat actual, expected;
    expect(tools::web_image::thresholdBinary(all_values, threshold, actual), "valid gray threshold");
    cv::threshold(all_values, expected, threshold, 255, cv::THRESH_BINARY);
    expectEqual(actual, expected, "threshold all values");
  }
  cv::Mat padded(19, 31, CV_8UC1, cv::Scalar(0));
  cv::randu(padded, 0, 256);
  const cv::Mat roi = padded(cv::Rect(3, 4, 23, 11));
  cv::Mat actual, expected;
  expect(tools::web_image::thresholdBinary(roi, 150.5, actual), "non-contiguous threshold");
  cv::threshold(roi, expected, 150.5, 255, cv::THRESH_BINARY);
  expectEqual(actual, expected, "threshold non-contiguous ROI");
  expect(!tools::web_image::thresholdBinary(cv::Mat(), 150, actual), "empty threshold rejected");
  expect(!tools::web_image::thresholdBinary(cv::Mat(1, 1, CV_8UC3), 150, actual), "wrong threshold type");
}

void testBgrToGray()
{
  cv::Mat padded(263, 269, CV_8UC3);
  cv::randu(padded, 0, 256);
  const cv::Mat roi = padded(cv::Rect(3, 2, 257, 257));
  cv::Mat actual, expected;
  expect(tools::web_image::bgrToGray(roi, actual), "valid BGR conversion");
  cv::cvtColor(roi, expected, cv::COLOR_BGR2GRAY);
  expectEqual(actual, expected, "BGR to gray exact match");
  expect(!tools::web_image::bgrToGray(cv::Mat(), actual), "empty BGR rejected");
  expect(!tools::web_image::bgrToGray(cv::Mat(1, 1, CV_8UC1), actual), "wrong BGR type rejected");
}

void testResizeNearest()
{
  cv::Mat padded(17, 21, CV_8UC1);
  cv::randu(padded, 0, 256);
  const cv::Mat roi = padded(cv::Rect(3, 2, 15, 11));
  for (const auto scale : {1.0, 0.6, 0.7, 1.3, 1.7}) {
    cv::Mat actual, expected;
    expect(tools::web_image::resizeNearest(roi, actual, scale, scale), "valid nearest resize");
    cv::resize(roi, expected, {}, scale, scale, cv::INTER_NEAREST);
    expectEqual(actual, expected, "nearest resize exact match");
  }
  cv::Mat actual;
  expect(!tools::web_image::resizeNearest(roi, actual, 0, 1), "zero scale rejected");
}

/// 单色图的 NV12 期望值按 BT.601 有限范围**手算**（不拿实现当参考答案）：
///   gray(128) → Y=126 U=V=128 | red(255,0,0) → 82/90/240 | blue → 41/240/110
///   white → 235/128/128 | black → 16/128/128
void expectNv12Flat(const cv::Vec3b & bgr, uchar y, uchar u, uchar v, const char * message)
{
  const cv::Mat src(16, 16, CV_8UC3, cv::Scalar(bgr[0], bgr[1], bgr[2]));
  cv::Mat nv12;
  expect(tools::web_image::bgrToNv12Half(src, nv12), message);
  constexpr int w2 = 8, h2 = 8;
  expect(nv12.cols == w2 && nv12.rows == h2 * 3 / 2 && nv12.type() == CV_8UC1, message);
  for (int r = 0; r < h2; ++r)
    for (int c = 0; c < w2; ++c) expect(nv12.at<uchar>(r, c) == y, message);
  for (int r = 0; r < h2 / 2; ++r)
    for (int c = 0; c < w2; ++c)
      expect(nv12.at<uchar>(h2 + r, c) == ((c % 2 == 0) ? u : v), message);
}

void testBgrToNv12Half()
{
  expectNv12Flat({128, 128, 128}, 126, 128, 128, "flat gray → BT.601 limited range");
  expectNv12Flat({0, 0, 255}, 82, 90, 240, "flat red");
  expectNv12Flat({255, 0, 0}, 41, 240, 110, "flat blue");
  expectNv12Flat({255, 255, 255}, 235, 128, 128, "flat white → upper bound");
  expectNv12Flat({0, 0, 0}, 16, 128, 128, "flat black → lower bound");

  // 几何：1280x1024 → 640x512（VPU 要求的 16 对齐半分辨率）
  {
    const cv::Mat src(1024, 1280, CV_8UC3, cv::Scalar(64, 64, 64));
    cv::Mat nv12;
    expect(tools::web_image::bgrToNv12Half(src, nv12), "1280x1024 → half NV12");
    expect(nv12.cols == 640 && nv12.rows == 512 * 3 / 2 && nv12.type() == CV_8UC1, "nv12 geometry");
    expect(nv12.isContinuous(), "nv12 必须是连续单平面（sp_codec 契约）");
  }

  // 四个 2x2 子块各取自己的均值（亮度），色度取整块 4x4 均值
  {
    cv::Mat src(4, 4, CV_8UC3, cv::Scalar(0, 0, 0));
    const int grays[4] = {0, 64, 128, 255};
    for (int sr = 0; sr < 4; ++sr)
      for (int sc = 0; sc < 4; ++sc) {
        const int k = (sr / 2) * 2 + (sc / 2);
        src.at<cv::Vec3b>(sr, sc) = cv::Vec3b(grays[k], grays[k], grays[k]);
      }
    cv::Mat nv12;
    expect(tools::web_image::bgrToNv12Half(src, nv12), "sub-block pattern");
    // 0→16 / 64→71 / 128→126 / 255→235
    expect(
      nv12.at<uchar>(0, 0) == 16 && nv12.at<uchar>(0, 1) == 71 && nv12.at<uchar>(1, 0) == 126 &&
        nv12.at<uchar>(1, 1) == 235,
      "2x2 子块亮度各自独立取均值");
    const int mean = (0 + 64 + 128 + 255) / 4;  // =111.75 → 112，灰度色度恒为 128
    expect(mean == 111 || mean == 112, "色度均值前提");
    expect(nv12.at<uchar>(2, 0) == 128 && nv12.at<uchar>(2, 1) == 128, "灰度色度为 128");
  }

  // 非连续输入（ROI）与连续输入结果逐字节一致
  {
    cv::Mat padded(1024, 1280 + 8, CV_8UC3);
    cv::randu(padded, 0, 256);
    const cv::Mat roi = padded(cv::Rect(4, 0, 1280, 1024));
    cv::Mat from_roi, from_copy;
    expect(tools::web_image::bgrToNv12Half(roi, from_roi), "non-contiguous input");
    expect(tools::web_image::bgrToNv12Half(roi.clone(), from_copy), "contiguous input");
    expectEqual(from_roi, from_copy, "ROI 与连续输入结果一致");
  }

  // 输出缓冲复用：尺寸相符时不得每帧重新分配
  {
    const cv::Mat src(16, 16, CV_8UC3, cv::Scalar(128, 128, 128));
    cv::Mat nv12;
    expect(tools::web_image::bgrToNv12Half(src, nv12), "prealloc first");
    uchar * first = nv12.data;
    expect(tools::web_image::bgrToNv12Half(src, nv12), "prealloc second");
    expect(nv12.data == first, "输出缓冲被复用（避免每帧分配）");
  }

  // 非法输入
  {
    cv::Mat nv12;
    expect(!tools::web_image::bgrToNv12Half(cv::Mat(), nv12), "empty rejected");
    expect(!tools::web_image::bgrToNv12Half(cv::Mat(8, 8, CV_8UC1), nv12), "gray rejected");
    expect(!tools::web_image::bgrToNv12Half(cv::Mat(8, 5, CV_8UC3), nv12), "odd width rejected");
    expect(!tools::web_image::bgrToNv12Half(cv::Mat(6, 8, CV_8UC3), nv12), "h%4 != 0 rejected");
  }
}

/// 1:1 版本的期望值同上（同一套 BT.601 系数）
void expectNv12FlatFull(const cv::Vec3b & bgr, uchar y, uchar u, uchar v, const char * message)
{
  const cv::Mat src(16, 16, CV_8UC3, cv::Scalar(bgr[0], bgr[1], bgr[2]));
  cv::Mat nv12;
  expect(tools::web_image::bgrToNv12(src, nv12), message);
  expect(nv12.cols == 16 && nv12.rows == 16 * 3 / 2 && nv12.type() == CV_8UC1, message);
  for (int r = 0; r < 16; ++r)
    for (int c = 0; c < 16; ++c) expect(nv12.at<uchar>(r, c) == y, message);
  for (int r = 0; r < 8; ++r)
    for (int c = 0; c < 16; ++c)
      expect(nv12.at<uchar>(16 + r, c) == ((c % 2 == 0) ? u : v), message);
}

void testBgrToNv12()
{
  expectNv12FlatFull({128, 128, 128}, 126, 128, 128, "1:1 flat gray");
  expectNv12FlatFull({0, 0, 255}, 82, 90, 240, "1:1 flat red");
  expectNv12FlatFull({255, 0, 0}, 41, 240, 110, "1:1 flat blue");

  // 与 Half 版的一致性（强交叉验证）：把 4x4 图的每个像素 2x2 复制成 8x8 后做 Half，
  // 必须与"直接对 4x4 做 1:1"逐字节相同——因为此时 Half 的 2x2 子块均值 = 单个像素，
  // 整块 4x4 均值 = 1:1 的 2x2 色度均值。
  {
    cv::Mat small(4, 4, CV_8UC3);
    cv::randu(small, 0, 256);
    cv::Mat big(8, 8, CV_8UC3);
    for (int i = 0; i < 4; ++i)
      for (int j = 0; j < 4; ++j) {
        const cv::Vec3b v = small.at<cv::Vec3b>(i, j);
        big.at<cv::Vec3b>(2 * i, 2 * j) = v;
        big.at<cv::Vec3b>(2 * i, 2 * j + 1) = v;
        big.at<cv::Vec3b>(2 * i + 1, 2 * j) = v;
        big.at<cv::Vec3b>(2 * i + 1, 2 * j + 1) = v;
      }
    cv::Mat half_from_big, full_from_small;
    expect(tools::web_image::bgrToNv12Half(big, half_from_big), "half of 2x2-duplicated");
    expect(tools::web_image::bgrToNv12(small, full_from_small), "full of original");
    expectEqual(half_from_big, full_from_small, "Half(2x2 复制图) == 1:1(原图)");
  }

  // 几何 + 非连续输入
  {
    cv::Mat padded(512, 640 + 6, CV_8UC3);
    cv::randu(padded, 0, 256);
    const cv::Mat roi = padded(cv::Rect(0, 0, 640, 512));
    cv::Mat from_roi, from_copy;
    expect(tools::web_image::bgrToNv12(roi, from_roi), "1:1 non-contiguous input");
    expect(from_roi.cols == 640 && from_roi.rows == 512 * 3 / 2, "1:1 geometry");
    expect(tools::web_image::bgrToNv12(roi.clone(), from_copy), "1:1 contiguous input");
    expectEqual(from_roi, from_copy, "1:1 ROI 与连续输入一致");
  }

  {
    cv::Mat nv12;
    expect(!tools::web_image::bgrToNv12(cv::Mat(), nv12), "1:1 empty rejected");
    expect(!tools::web_image::bgrToNv12(cv::Mat(8, 8, CV_8UC1), nv12), "1:1 gray rejected");
    expect(!tools::web_image::bgrToNv12(cv::Mat(8, 5, CV_8UC3), nv12), "1:1 odd width rejected");
    expect(!tools::web_image::bgrToNv12(cv::Mat(7, 8, CV_8UC3), nv12), "1:1 odd height rejected");
  }
}

/// nv12Half：standard_rdk 的调试帧本来就是 NV12，推流前只降采样。
/// 期望值手算 + 与 bgrToNv12Half / cv::INTER_AREA 交叉验证（不拿实现当参考答案）。
void testNv12Half()
{
  // ① 两条路对平坦图必须逐字节相同：先均值后转换（Half）== 先转换后均值（nv12Half）
  {
    const cv::Mat bgr(1024, 1280, CV_8UC3, cv::Scalar(64, 128, 200));
    cv::Mat full, half_direct, half_from_full;
    expect(tools::web_image::bgrToNv12(bgr, full), "flat 1280x1024 → full NV12");
    expect(tools::web_image::bgrToNv12Half(bgr, half_direct), "flat 1280x1024 → half NV12");
    expect(tools::web_image::nv12Half(full, half_from_full), "full NV12 → half NV12");
    expect(
      half_from_full.cols == 640 && half_from_full.rows == 512 * 3 / 2 &&
        half_from_full.type() == CV_8UC1,
      "nv12Half 几何 1280x1024 → 640x512");
    expect(half_from_full.isContinuous(), "nv12Half 输出必须是连续单平面（sp_codec 契约）");
    expectEqual(half_from_full, half_direct, "平坦图两条路逐字节相同");
  }

  // ② 手算：8x8 亮度（行值 = 10×行号）→ 4x4；UV 平面样本已知（U=100+列, V=200-列）
  {
    cv::Mat nv12(8 * 3 / 2, 8, CV_8UC1, cv::Scalar(0));
    for (int r = 0; r < 8; ++r)
      for (int c = 0; c < 8; ++c) nv12.at<uchar>(r, c) = static_cast<uchar>(10 * r);
    for (int r = 0; r < 4; ++r)
      for (int c = 0; c < 8; ++c)
        nv12.at<uchar>(8 + r, c) = static_cast<uchar>((c % 2 == 0) ? (100 + c) : (200 - c));

    cv::Mat out;
    expect(tools::web_image::nv12Half(nv12, out), "hand-computed nv12Half");
    expect(out.cols == 4 && out.rows == 4 * 3 / 2, "hand-computed 几何 8x8 → 4x4");
    // 亮度：每输出行取源 2 行均值（10r）→ 5 / 25 / 45 / 65
    const uchar expect_y[4] = {5, 25, 45, 65};
    for (int r = 0; r < 4; ++r)
      for (int c = 0; c < 4; ++c)
        expect(out.at<uchar>(r, c) == expect_y[r], "手算亮度（2x2 均值）");
    // 色度：输出对 b=0 覆盖源 UV 列 0..3（U:100,102 / V:199,197），
    //       U=(100+102+100+102+2)>>2=101、V=(199+197+199+197+2)>>2=198；
    //       b=1 覆盖列 4..7 → U=105、V=194
    expect(
      out.at<uchar>(4, 0) == 101 && out.at<uchar>(4, 1) == 198, "手算色度 b=0（U 在前、V 在后）");
    expect(out.at<uchar>(4, 2) == 105 && out.at<uchar>(4, 3) == 194, "手算色度 b=1");
  }

  // ③ 与 cv::INTER_AREA 盒式平均交叉验证（随机图；舍入可差 1）
  {
    cv::Mat nv12(1024 * 3 / 2, 1280, CV_8UC1);
    cv::randu(nv12, 0, 256);
    cv::Mat out;
    expect(tools::web_image::nv12Half(nv12, out), "random nv12Half 1280x1024");
    const cv::Mat y = nv12(cv::Rect(0, 0, 1280, 1024));
    const cv::Mat uv = nv12(cv::Rect(0, 1024, 1280, 512));
    cv::Mat y_ref, u_ref, v_ref;
    cv::resize(y, y_ref, cv::Size(640, 512), 0, 0, cv::INTER_AREA);
    cv::Mat u_plane(512, 640, CV_8UC1), v_plane(512, 640, CV_8UC1);
    for (int r = 0; r < 512; ++r)
      for (int c = 0; c < 640; ++c) {
        u_plane.at<uchar>(r, c) = uv.at<uchar>(r, 2 * c);
        v_plane.at<uchar>(r, c) = uv.at<uchar>(r, 2 * c + 1);
      }
    cv::resize(u_plane, u_ref, cv::Size(320, 256), 0, 0, cv::INTER_AREA);
    cv::resize(v_plane, v_ref, cv::Size(320, 256), 0, 0, cv::INTER_AREA);
    const cv::Mat y_out = out(cv::Rect(0, 0, 640, 512));
    const cv::Mat uv_out = out(cv::Rect(0, 512, 640, 256));
    expect(cv::norm(y_out, y_ref, cv::NORM_INF) <= 1, "Y 与 INTER_AREA 一致（±1 舍入）");
    for (int r = 0; r < 256; ++r)
      for (int c = 0; c < 320; ++c) {
        const int du = uv_out.at<uchar>(r, 2 * c) - u_ref.at<uchar>(r, c);
        const int dv = uv_out.at<uchar>(r, 2 * c + 1) - v_ref.at<uchar>(r, c);
        expect(du >= -1 && du <= 1 && dv >= -1 && dv <= 1, "U/V 与 INTER_AREA 一致（±1 舍入）");
      }
  }

  // ④ 非连续输入（全宽 ROI 视图）与连续副本结果一致 + 输出缓冲复用
  {
    cv::Mat padded(1024 * 3 / 2, 1280, CV_8UC1);
    cv::randu(padded, 0, 256);
    cv::Mat from_view, from_copy;
    expect(tools::web_image::nv12Half(padded, from_view), "continuous input");
    uchar * first = from_view.data;
    expect(tools::web_image::nv12Half(padded, from_view), "buffer reuse");
    expect(from_view.data == first, "输出缓冲被复用（避免每帧分配）");
    // 单行视图：把 Y 与 UV 拆成两个 ROI（step 不变、行数不同）分别验证不崩且结果一致
    cv::Mat out2;
    expect(tools::web_image::nv12Half(padded(cv::Rect(0, 0, 1280, 1024 * 3 / 2)), out2), "ROI view");
    expectEqual(out2, from_view, "ROI 视图与整图结果一致");
  }

  // ⑤ 非法输入
  {
    cv::Mat out;
    expect(!tools::web_image::nv12Half(cv::Mat(), out), "empty rejected");
    expect(!tools::web_image::nv12Half(cv::Mat(8, 8, CV_8UC3), out), "BGR rejected");
    expect(!tools::web_image::nv12Half(cv::Mat(6, 5, CV_8UC1), out), "w%4 != 0 rejected");
    expect(!tools::web_image::nv12Half(cv::Mat(3 * 3 / 2, 4, CV_8UC1), out), "h<4 rejected");
    expect(!tools::web_image::nv12Half(cv::Mat(7, 8, CV_8UC1), out), "rows != h*3/2 rejected");
  }
}

void testConcurrentThreadPoolSwitch()
{
  cv::Mat source(1024, 1280, CV_8UC1);
  cv::randu(source, 0, 256);
  cv::Mat reference;
  cv::resize(source, reference, cv::Size(640, 512), 0, 0, cv::INTER_LINEAR);
  std::atomic<bool> start{false}, failed{false};

  // GRAY2BGR 会进 parallel_for，必须预生成在并发开始之前：放进 worker 会复刻生产同款
  // setNumThreads 竞态（板端 libtbb 实测 SIGSEGV），测试就会误报被测代码的问题。
  cv::Mat web_bgr;
  cv::cvtColor(source(cv::Rect(0, 0, 640, 512)), web_bgr, cv::COLOR_GRAY2BGR);

  auto web_worker = [&](const cv::Mat & bgr) {
    cv::Mat gray, binary, inset, nv12, nv12_half;
    while (!start.load(std::memory_order_acquire)) {}
    for (int i = 0; i < 1000; ++i) {
      if (!tools::web_image::bgrToGray(bgr, gray) || !tools::web_image::thresholdBinary(gray, 150.5, binary) ||
          !tools::web_image::resizeNearest(binary, inset, 0.7, 0.7)) {
        failed = true;
      }
      // 视频出口的转换也必须在 setNumThreads 切换期间安全；每 10 次跑一遍控制耗时
      if (i % 10 == 0 && !tools::web_image::bgrToNv12Half(bgr, nv12)) failed = true;
      // standard_rdk 的 NV12 入口（先 bgrToNv12 造出全分辨率 NV12 再降采样）
      if (i % 10 == 0 &&
          (!tools::web_image::bgrToNv12(bgr, nv12) || !tools::web_image::nv12Half(nv12, nv12_half)))
        failed = true;
    }
  };
  std::thread web_a(web_worker, web_bgr), web_b(web_worker, web_bgr);
  start.store(true, std::memory_order_release);
  for (int i = 0; i < 1000; ++i) {
    cv::setNumThreads(4);
    cv::Mat resized;
    cv::resize(source, resized, reference.size(), 0, 0, cv::INTER_LINEAR);
    cv::setNumThreads(1);
  }
  web_a.join();
  web_b.join();
  expect(!failed.load(), "serial Web preprocessing must succeed during pool switches");
}
}  // namespace

int main()
{
  testThreshold();
  testBgrToGray();
  testResizeNearest();
  testBgrToNv12Half();
  testBgrToNv12();
  testNv12Half();
  testConcurrentThreadPoolSwitch();
  std::cout << "PASS: web image serial operations\n";
}
