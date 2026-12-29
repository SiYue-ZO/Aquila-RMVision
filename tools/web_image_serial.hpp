#ifndef TOOLS__WEB_IMAGE_SERIAL_HPP_
#define TOOLS__WEB_IMAGE_SERIAL_HPP_

// Web 调试线程专用的串行图像基本操作。
//
// standard_rdk 主循环会在 letterbox 前后切换 cv::setNumThreads(4/1)。该设置重建的是
// 进程共享的 TBB arena，因此 Web 线程不能调用任何可能进入 cv::parallel_for_ 的 imgproc
// 操作。此文件只依赖 OpenCV core 的 Mat/Size 类型，所有像素处理均为显式串行循环。

#include <opencv2/core.hpp>

#include <algorithm>
#include <cmath>

namespace tools::web_image
{

/// 等价于 CV_8UC1 的 cv::threshold(..., THRESH_BINARY)。
/// OpenCV 对 8-bit 输入先将阈值向下取整；非连续 ROI 按各自 step 逐行处理。
inline bool thresholdBinary(const cv::Mat & gray, double threshold, cv::Mat & binary)
{
  if (gray.empty() || gray.type() != CV_8UC1 || !std::isfinite(threshold)) return false;

  const int t = static_cast<int>(std::floor(threshold));
  binary.create(gray.rows, gray.cols, CV_8UC1);
  for (int y = 0; y < gray.rows; ++y) {
    const uchar * src = gray.ptr<uchar>(y);
    uchar * dst = binary.ptr<uchar>(y);
    for (int x = 0; x < gray.cols; ++x) dst[x] = src[x] > t ? 255 : 0;
  }
  return true;
}

/// 等价于 CV_8UC3 的 cv::cvtColor(..., COLOR_BGR2GRAY)。
/// 系数和舍入位数来自 OpenCV RGB2Gray<uchar>：B=3735、G=19235、R=9798，shift=15。
inline bool bgrToGray(const cv::Mat & bgr, cv::Mat & gray)
{
  if (bgr.empty() || bgr.type() != CV_8UC3) return false;

  gray.create(bgr.rows, bgr.cols, CV_8UC1);
  constexpr int kB = 3735, kG = 19235, kR = 9798, kRound = 1 << 14;
  for (int y = 0; y < bgr.rows; ++y) {
    const cv::Vec3b * src = bgr.ptr<cv::Vec3b>(y);
    uchar * dst = gray.ptr<uchar>(y);
    for (int x = 0; x < bgr.cols; ++x) {
      const auto & pixel = src[x];
      dst[x] = static_cast<uchar>((pixel[0] * kB + pixel[1] * kG + pixel[2] * kR + kRound) >> 15);
    }
  }
  return true;
}

/// 等价于 cv::resize(src, dst, {}, fx, fy, INTER_NEAREST)。
/// Web 面板只缩放单通道二值图；此实现保留 OpenCV 的输出尺寸和 floor(x / scale) 采样规则。
inline bool resizeNearest(const cv::Mat & src, cv::Mat & dst, double fx, double fy)
{
  if (src.empty() || src.type() != CV_8UC1 || !std::isfinite(fx) || !std::isfinite(fy) || fx <= 0 ||
      fy <= 0) {
    return false;
  }

  const int width = cvRound(src.cols * fx);
  const int height = cvRound(src.rows * fy);
  if (width <= 0 || height <= 0) return false;

  dst.create(height, width, CV_8UC1);
  for (int y = 0; y < height; ++y) {
    const int sy = std::min(src.rows - 1, static_cast<int>(std::floor(y / fy)));
    const uchar * src_row = src.ptr<uchar>(sy);
    uchar * dst_row = dst.ptr<uchar>(y);
    for (int x = 0; x < width; ++x) {
      const int sx = std::min(src.cols - 1, static_cast<int>(std::floor(x / fx)));
      dst_row[x] = src_row[sx];
    }
  }
  return true;
}

/// BT.601 有限范围定点系数（与 tools/web_encoder.hpp 解码侧的 nv12ToBgr 同一套标准，
/// 故"编码→解码"往返后亮度/颜色自洽）。期望值与教科书一致：
///   gray(128) → Y=126 U=V=128 | red(255,0,0) → 82/90/240 | blue → 41/240/110
///   white → 235/128/128 | black → 16/128/128
namespace bt601
{
inline uchar luma(int b, int g, int r)
{
  const int v = (16843 * r + 33030 * g + 6423 * b + (1 << 15)) >> 16;
  return static_cast<uchar>(std::min(235, std::max(16, v + 16)));
}

inline uchar chromaU(int b, int g, int r)
{
  const int v = (-9699 * r - 19071 * g + 28770 * b + (1 << 15)) >> 16;
  return static_cast<uchar>(std::min(240, std::max(16, v + 128)));
}

inline uchar chromaV(int b, int g, int r)
{
  const int v = (28770 * r - 24117 * g - 4653 * b + (1 << 15)) >> 16;
  return static_cast<uchar>(std::min(240, std::max(16, v + 128)));
}
}  // namespace bt601

/// BGR → NV12（**同分辨率**，不缩放）：亮度逐像素，色度取 2x2 均值。
/// 调用方给的画面已经是显示尺寸（如 640x512）时用这个；若仍持有 2 倍尺寸（1280x1024）
/// 用 bgrToNv12Half。两个函数都**全串行**，理由见 bgrToNv12Half 注释。
/// 约束（不满足返回 false）：CV_8UC3；宽偶 ≥4；高偶 ≥4（NV12 的 UV 平面行数 = h/2）。
inline bool bgrToNv12(const cv::Mat & bgr, cv::Mat & nv12)
{
  if (bgr.empty() || bgr.type() != CV_8UC3) return false;
  const int w = bgr.cols, h = bgr.rows;
  if (w < 4 || h < 4 || (w % 2) != 0 || (h % 2) != 0) return false;

  if (nv12.type() != CV_8UC1 || nv12.cols != w || nv12.rows != h * 3 / 2)
    nv12.create(h * 3 / 2, w, CV_8UC1);
  if (nv12.data == nullptr || !nv12.isContinuous()) return false;
  uchar * yplane = nv12.data;
  uchar * uvplane = nv12.data + static_cast<size_t>(w) * h;

  for (int r = 0; r < h; ++r) {
    const uchar * row = bgr.ptr<uchar>(r);
    uchar * yrow = yplane + static_cast<size_t>(r) * w;
    for (int c = 0; c < w; ++c) {
      const int i = 3 * c;
      yrow[c] = bt601::luma(row[i], row[i + 1], row[i + 2]);
    }
  }
  for (int a = 0; a < h / 2; ++a) {
    const uchar * row0 = bgr.ptr<uchar>(2 * a);
    const uchar * row1 = bgr.ptr<uchar>(2 * a + 1);
    uchar * uvrow = uvplane + static_cast<size_t>(a) * w;
    for (int b = 0; b < w / 2; ++b) {
      const int i = 3 * (2 * b), j = 3 * (2 * b + 1);
      const int B = (row0[i] + row1[i] + row0[j] + row1[j] + 2) >> 2;
      const int G = (row0[i + 1] + row1[i + 1] + row0[j + 1] + row1[j + 1] + 2) >> 2;
      const int R = (row0[i + 2] + row1[i + 2] + row0[j + 2] + row1[j + 2] + 2) >> 2;
      uvrow[2 * b] = bt601::chromaU(B, G, R);
      uvrow[2 * b + 1] = bt601::chromaV(B, G, R);
    }
  }
  return true;
}

/// BGR(全分辨率) → 半分辨率 NV12（单平面、Y 后紧随交错 UV），**全串行**实现。
///
/// 用途：需要从 BGR 诊断帧获得半分辨率预览时，直接生成编码器接受的 NV12 单平面。
/// VPU 另要求输出宽高 16 对齐。**不得**改用 cv::resize/cvtColor：
/// 这两个算子对 1.3MP 会进 parallel_for，与主循环的 setNumThreads 切换撞 use-after-free
/// （docs/pitfalls/runtime_constraints.md、本文件头）。
///
/// 算法：把输入按 4x4 分块，每块产出 2x2 个 Y + 1 对 UV（即 2x2 均值下采样 + BT.601 有限
/// 范围色度下采样），单遍完成 ⇒ 每 4 个输出像素只读 16 次输入（读放大最小）。
///
/// 约束（不满足返回 false）：输入 CV_8UC3；宽为偶数且 ≥4；高能被 4 整除且 ≥4
/// （NV12 的 UV 平面行数 = h/4 必须为整数）。注意 VPU 侧还要求输出宽高 16 对齐
/// （640x512 满足），那是编码器创建时的检查，不在本函数（本函数只管 NV12 自身的合法性）。
/// 输出 Mat 若已预分配且尺寸类型相符则复用（不重复分配）；非连续输入（ROI）可用，按行取 ptr。
inline bool bgrToNv12Half(const cv::Mat & bgr, cv::Mat & nv12)
{
  if (bgr.empty() || bgr.type() != CV_8UC3) return false;
  const int w = bgr.cols, h = bgr.rows;
  if (w < 4 || h < 4 || (w % 2) != 0 || (h % 4) != 0) return false;

  const int w2 = w / 2, h2 = h / 2;  // 输出 Y 尺寸
  if (nv12.type() != CV_8UC1 || nv12.cols != w2 || nv12.rows != h2 * 3 / 2)
    nv12.create(h2 * 3 / 2, w2, CV_8UC1);
  if (nv12.data == nullptr || !nv12.isContinuous()) return false;
  uchar * yplane = nv12.data;
  uchar * uvplane = nv12.data + static_cast<size_t>(w2) * h2;

  for (int a = 0; a < h2 / 2; ++a) {    // 每个 a 对应 4 行输入 / 2 行输出 Y
    for (int b = 0; b < w2 / 2; ++b) {  // 每个 b 对应 4 列输入 / 2 列输出 Y
      int sub_b[4] = {0, 0, 0, 0}, sub_g[4] = {0, 0, 0, 0}, sub_r[4] = {0, 0, 0, 0};
      int all_b = 0, all_g = 0, all_r = 0;
      for (int sr = 0; sr < 4; ++sr) {
        const uchar * row = bgr.ptr<uchar>(4 * a + sr);
        for (int sc = 0; sc < 4; ++sc) {
          const int i = 3 * (4 * b + sc);
          const int B = row[i], G = row[i + 1], R = row[i + 2];
          const int k = (sr / 2) * 2 + (sc / 2);  // 2x2 子块编号 0..3
          sub_b[k] += B;
          sub_g[k] += G;
          sub_r[k] += R;
          all_b += B;
          all_g += G;
          all_r += R;
        }
      }
      // 四个 2x2 子块均值 → 四个输出亮度（子块 k → 输出 (2a + k/2, 2b + k%2)）
      for (int k = 0; k < 4; ++k) {
        const int ob = 2 * b + (k % 2);
        const int orow = 2 * a + (k / 2);
        yplane[static_cast<size_t>(orow) * w2 + ob] =
          bt601::luma((sub_b[k] + 2) >> 2, (sub_g[k] + 2) >> 2, (sub_r[k] + 2) >> 2);
      }
      // 整块 4x4 均值 → 一对 UV（色度是 2x2 下采样相对 Y，故覆盖 4x4 输入）
      const int mean_b = (all_b + 8) >> 4, mean_g = (all_g + 8) >> 4, mean_r = (all_r + 8) >> 4;
      uchar * uvrow = uvplane + static_cast<size_t>(a) * w2;
      uvrow[2 * b] = bt601::chromaU(mean_b, mean_g, mean_r);
      uvrow[2 * b + 1] = bt601::chromaV(mean_b, mean_g, mean_r);
    }
  }
  return true;
}

/// NV12(全分辨率单平面) → 半分辨率 NV12：Y 取 2x2 均值、UV 取 2x2 均值。
///
/// 用途：standard_rdk 的调试帧**本来就是 NV12**（相机原生格式 hbmem NV12 + 直接叠绘），
/// 推流前只需降采样 —— 绕道 BGR 要多两次全幅转换，既费时又丢精度（§6 纪律下还不能用
/// cvtColor/resize）。Y 的 2x2 均值与 UV 的 2x2 均值覆盖同一块 4x4 亮度区域，
/// 与 bgrToNv12Half 的色度口径一致（两者对**平坦 4x4 块**逐字节相同，见单测）。
/// **全串行**：本函数在推流 worker 线程内执行，不得引入任何 parallel_for
/// （docs/pitfalls/runtime_constraints.md）。
///
/// 约束（不满足返回 false）：CV_8UC1；cols = w 能被 4 整除且 ≥4；rows = h*3/2，
/// 其中 h 能被 4 整除且 ≥4（UV 平面高 = h/2 需为偶数才能 2x2 平均）。
/// 输入可用非连续视图（ROI，按 step 逐行取）；输出 Mat 若已预分配且尺寸类型相符则复用
/// （不重复分配），且必须是连续单平面（sp_codec 契约）。
inline bool nv12Half(const cv::Mat & src, cv::Mat & dst)
{
  if (src.empty() || src.type() != CV_8UC1) return false;
  const int w = src.cols;
  if (w < 4 || (w % 4) != 0) return false;
  const int h = src.rows / 3 * 2;  // NV12：总行数 = h*3/2
  if (h < 4 || (h % 4) != 0 || src.rows != h * 3 / 2) return false;

  const int w2 = w / 2, h2 = h / 2;
  if (dst.type() != CV_8UC1 || dst.cols != w2 || dst.rows != h2 * 3 / 2)
    dst.create(h2 * 3 / 2, w2, CV_8UC1);
  if (dst.data == nullptr || !dst.isContinuous()) return false;

  uchar * dy = dst.data;
  uchar * duv = dst.data + static_cast<size_t>(w2) * h2;

  for (int oy = 0; oy < h2; ++oy) {  // 每输出行读 2 行亮度
    const uchar * r0 = src.ptr<uchar>(2 * oy);
    const uchar * r1 = src.ptr<uchar>(2 * oy + 1);
    uchar * drow = dy + static_cast<size_t>(oy) * w2;
    for (int ox = 0; ox < w2; ++ox) {
      const int i = 2 * ox;
      drow[ox] = static_cast<uchar>((r0[i] + r0[i + 1] + r1[i] + r1[i + 1] + 2) >> 2);
    }
  }
  for (int a = 0; a < h2 / 2; ++a) {  // 每输出 UV 行覆盖 2 行 UV = 4 行亮度
    const uchar * u0 = src.ptr<uchar>(h + 2 * a);
    const uchar * u1 = src.ptr<uchar>(h + 2 * a + 1);
    uchar * drow = duv + static_cast<size_t>(a) * w2;
    for (int b = 0; b < w2 / 2; ++b) {  // 每输出 UV 对覆盖 2 对 UV = 4 列亮度
      const int i = 4 * b;
      drow[2 * b] = static_cast<uchar>((u0[i] + u0[i + 2] + u1[i] + u1[i + 2] + 2) >> 2);
      drow[2 * b + 1] = static_cast<uchar>((u0[i + 1] + u0[i + 3] + u1[i + 1] + u1[i + 3] + 2) >> 2);
    }
  }
  return true;
}

}  // namespace tools::web_image

#endif  // TOOLS__WEB_IMAGE_SERIAL_HPP_
