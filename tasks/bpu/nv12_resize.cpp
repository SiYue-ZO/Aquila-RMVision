// NV12 非整数倍 letterbox 重采样（中心对齐双线性，定点实现）。
//
// 为什么要有这个文件：探测器通用 letterbox 分支原先用 cv::resize(INTER_LINEAR) 直接写入
// staging_ 里带 pad 的子矩阵，实测在 A55 上 ~21 ns/采样点（432k 采样点 ≈ 9 ms），远高于这条
// 链的内存下界（读 1.8 MB + 写 0.46 MB ⇒ 0.5~0.9 ms）。本文件按 OpenCV 同款定点方案
// （11 位系数、两级相乘共 22 位、只在最后四舍五入一次）实现同一个几何映射，
// 目标是逐像素与 cv::resize 一致或 ≤±1 LSB（沿用 bpu_detector.cpp 的既有约定）。
//
// 约定（与 tasks/bpu/bayer_to_nv12.cpp 一致）：导出 _scalar / _neon 双符号 + 分派入口；
// 非 aarch64 平台把 _neon 符号降级为标量转调，使对拍工具在任何平台都能同时调两个符号。
#include "nv12_resize.hpp"

#include <algorithm>
#include <cmath>

#if defined(__aarch64__)
#include <arm_neon.h>
#define BPU_NV12_RESIZE_NEON 1
#endif

namespace bpu
{
namespace
{
constexpr int kCoefBits = 11;               // 与 OpenCV INTER_RESIZE_COEF_BITS 一致
constexpr int kCoefScale = 1 << kCoefBits;  // 2048
constexpr int kTotalBits = 2 * kCoefBits;   // 22：两级定点相乘后的总位数
constexpr uint32_t kRound = 1u << (kTotalBits - 1);

/// 与 OpenCV saturate_cast<short>(fx * INTER_RESIZE_COEF_SCALE) 同款：就近取整（half-to-even）
uint16_t quantizeAlpha(float frac)
{
  const int v = static_cast<int>(std::nearbyint(frac * static_cast<float>(kCoefScale)));
  return static_cast<uint16_t>(std::clamp(v, 0, kCoefScale));
}

/// 生成单轴系数（中心对齐 + 边界钳制）
/// 映射：fx = (i + 0.5) * src/out - 0.5；近 tap = floor(fx)、权重 frac(fx)
/// ⚠ 权重约定与 OpenCV 一致：alpha 是**远 tap（下标 +1）**的权重，近 tap 取 (2048 - alpha)。
///   写反会让边缘处差到 ~200 LSB（本项目踩过一次）。
/// 边界：t、f 越界时按「边缘复制」钳制（下采样不会触发；上采样时与 OpenCV 同为边缘行为）
void fillAxis(int src_n, int out_n, std::vector<int32_t> & off, std::vector<uint16_t> & alpha)
{
  const double scale = static_cast<double>(src_n) / static_cast<double>(out_n);
  for (int i = 0; i < out_n; ++i) {
    const float fx = static_cast<float>((i + 0.5) * scale - 0.5);
    int s = static_cast<int>(std::floor(fx));
    float frac = fx - static_cast<float>(s);
    if (s < 0) {
      s = 0;
      frac = 0.f;
    } else if (s > src_n - 2) {
      s = src_n - 2;
      frac = 0.f;
    }
    off[static_cast<size_t>(i)] = s;
    alpha[static_cast<size_t>(i)] = quantizeAlpha(frac);
  }
}
}  // namespace

ResizeTables::ResizeTables(int src_w, int src_h, int out_w, int out_h, int cn)
: src_w_(src_w), src_h_(src_h), out_w_(out_w), out_h_(out_h), cn_(cn >= 1 && cn <= 2 ? cn : 1)
{
  if (src_w < 2 || src_h < 2 || out_w < 1 || out_h < 1) return;
  x0_.resize(static_cast<size_t>(out_w));
  xa_.resize(static_cast<size_t>(out_w));
  y0_.resize(static_cast<size_t>(out_h));
  ya_.resize(static_cast<size_t>(out_h));
  fillAxis(src_w, out_w, x0_, xa_);
  fillAxis(src_h, out_h, y0_, ya_);

  // NEON 分块方案：每 8 个输出一块，预计算 gather 索引（相对块字节基准）与权重
  const int nb = (out_w + kBlock - 1) / kBlock;
  blocks_.resize(static_cast<size_t>(nb));
  for (int b = 0; b < nb; ++b) {
    BlockPlan & bp = blocks_[static_cast<size_t>(b)];
    const int first = b * kBlock;
    bp.base = x0_[static_cast<size_t>(first)] * cn_;
    for (int k = 0; k < kBlock; ++k) {
      const int i = std::min(first + k, out_w - 1);
      const int near = x0_[static_cast<size_t>(i)];
      const int far = std::min(near + 1, src_w - 1);
      const int rel_near = near * cn_ - bp.base;
      const int rel_far = far * cn_ - bp.base;
      bp.w_far[k] = xa_[static_cast<size_t>(i)];
      bp.w_near[k] = static_cast<uint16_t>(kCoefScale - xa_[static_cast<size_t>(i)]);
      bp.idx[0][k] = static_cast<uint8_t>(rel_near);          // t0, 通道 0
      bp.idx[1][k] = static_cast<uint8_t>(rel_far);           // t1, 通道 0
      bp.idx[2][k] = static_cast<uint8_t>(rel_near + (cn_ > 1 ? 1 : 0));  // t0, 通道 1
      bp.idx[3][k] = static_cast<uint8_t>(rel_far + (cn_ > 1 ? 1 : 0));   // t1, 通道 1
    }
  }
  valid_ = true;
}

void resize_bilinear_scalar(const ResizePlane & p, const ResizeTables & t)
{
  if (!t.valid() || p.src == nullptr || p.dst == nullptr) return;
  if (p.src_w != t.src_w() || p.src_h != t.src_h() || p.out_w != t.out_w() ||
      p.out_h != t.out_h())
    return;
  const int cn = (p.cn >= 1 && p.cn <= 4) ? p.cn : 1;

  const int32_t * x0 = t.x0();
  const uint16_t * xa = t.xa();
  const int32_t * y0 = t.y0();
  const uint16_t * ya = t.ya();

  for (int oy = 0; oy < p.out_h; ++oy) {
    const int r0 = y0[oy];
    const int r1 = std::min(r0 + 1, p.src_h - 1);
    const uint32_t b = ya[oy];  // 远 tap（下行）权重
    const uint32_t b0 = static_cast<uint32_t>(kCoefScale) - b;
    const uint8_t * s0 = p.src + static_cast<size_t>(r0) * p.src_stride;
    const uint8_t * s1 = p.src + static_cast<size_t>(r1) * p.src_stride;
    uint8_t * d = p.dst + static_cast<size_t>(p.off_y + oy) * p.dst_stride +
                  static_cast<size_t>(p.off_x) * cn;

    for (int ox = 0; ox < p.out_w; ++ox) {
      const int c0 = x0[ox] * cn;  // 元素 → 字节
      const int c1 = std::min(x0[ox] + 1, p.src_w - 1) * cn;
      const uint32_t a = xa[ox];  // 远 tap（右列）权重
      const uint32_t a0 = static_cast<uint32_t>(kCoefScale) - a;
      uint8_t * out = d + static_cast<size_t>(ox) * cn;
      for (int c = 0; c < cn; ++c) {
        // 横向两级中间量 ≤ 255*2048 = 522240（32 位无溢出），纵向再乘 2048 后 ≤ 1.07e9
        const uint32_t h0 = static_cast<uint32_t>(s0[c0 + c]) * a0 +
                            static_cast<uint32_t>(s0[c1 + c]) * a;
        const uint32_t h1 = static_cast<uint32_t>(s1[c0 + c]) * a0 +
                            static_cast<uint32_t>(s1[c1 + c]) * a;
        out[c] = static_cast<uint8_t>((h0 * b0 + h1 * b + kRound) >> kTotalBits);
      }
    }
  }
}

#if defined(BPU_NV12_RESIZE_NEON)

/// NEON 主路径（当前实现 cn=1，即 Y 平面；cn=2 的 UV 暂走标量，见文末说明）。
/// 每 8 个输出元素一块：预计算索引 + vqtbl2q_u8 从源行窗口 gather 两个 tap，
/// 按 11 位权重在 u32 中间量上做横向乘加，再与上下两行权重合成、四舍五入右移 22、
/// 两次饱和窄化写回。定点与舍入顺序与标量版完全一致 ⇒ 逐字节一致（由对拍组守）。
/// 越界说明：32 字节窗口可能读进下一行甚至 UV 平面，但都在同一 NV12 缓冲内；
/// 末尾块（不足 8 个元素）的多余 lane 结果被丢弃，只按 valid 个数落盘。
void resize_bilinear_neon(const ResizePlane & p, const ResizeTables & t)
{
  if (!t.valid() || p.src == nullptr || p.dst == nullptr) return;
  if (p.src_w != t.src_w() || p.src_h != t.src_h() || p.out_w != t.out_w() ||
      p.out_h != t.out_h())
    return;
  if (p.cn != 1) {  // UV（cn=2）需要 48 字节表 + 交错写回，暂未实现
    resize_bilinear_scalar(p, t);
    return;
  }

  const int32_t * y0 = t.y0();
  const uint16_t * ya = t.ya();
  const ResizeTables::BlockPlan * blocks = t.blocks();
  const int nb = t.block_count();
  constexpr int kB = ResizeTables::kBlock;

  for (int oy = 0; oy < p.out_h; ++oy) {
    const int r0 = y0[oy];
    const int r1 = std::min(r0 + 1, p.src_h - 1);
    const uint8_t * R0 = p.src + static_cast<size_t>(r0) * p.src_stride;
    const uint8_t * R1 = p.src + static_cast<size_t>(r1) * p.src_stride;
    uint8_t * D = p.dst + static_cast<size_t>(p.off_y + oy) * p.dst_stride + p.off_x;
    const uint16x8_t b_near = vdupq_n_u16(static_cast<uint16_t>(kCoefScale - ya[oy]));
    const uint16x8_t b_far = vdupq_n_u16(ya[oy]);

    for (int b = 0; b < nb; ++b) {
      const ResizeTables::BlockPlan & bp = blocks[b];
      const int valid = std::min(kB, p.out_w - b * kB);
      const uint8x16_t s0a = vld1q_u8(R0 + bp.base);
      const uint8x16_t s0b = vld1q_u8(R0 + bp.base + 16);
      const uint8x16_t s1a = vld1q_u8(R1 + bp.base);
      const uint8x16_t s1b = vld1q_u8(R1 + bp.base + 16);
      const uint8x16_t i0 = vld1q_u8(bp.idx[0]);
      const uint8x16_t i1 = vld1q_u8(bp.idx[1]);
      const uint16x8_t w_near = vld1q_u16(bp.w_near);
      const uint16x8_t w_far = vld1q_u16(bp.w_far);

      const uint8x16_t t0h = vqtbl2q_u8(uint8x16x2_t{s0a, s0b}, i0);
      const uint8x16_t t1h = vqtbl2q_u8(uint8x16x2_t{s0a, s0b}, i1);
      const uint8x16_t t0l = vqtbl2q_u8(uint8x16x2_t{s1a, s1b}, i0);
      const uint8x16_t t1l = vqtbl2q_u8(uint8x16x2_t{s1a, s1b}, i1);

      const uint16x8_t t0h16 = vmovl_u8(vget_low_u8(t0h));
      const uint16x8_t t1h16 = vmovl_u8(vget_low_u8(t1h));
      const uint16x8_t t0l16 = vmovl_u8(vget_low_u8(t0l));
      const uint16x8_t t1l16 = vmovl_u8(vget_low_u8(t1l));

      // 横向：h = t_near*w_near + t_far*w_far（≤ 255*2048 = 522240，u32 无溢出）
      const uint32x4_t h_top_lo = vmlal_u16(
        vmull_u16(vget_low_u16(t0h16), vget_low_u16(w_near)), vget_low_u16(t1h16),
        vget_low_u16(w_far));
      const uint32x4_t h_top_hi = vmlal_u16(
        vmull_u16(vget_high_u16(t0h16), vget_high_u16(w_near)), vget_high_u16(t1h16),
        vget_high_u16(w_far));
      const uint32x4_t h_bot_lo = vmlal_u16(
        vmull_u16(vget_low_u16(t0l16), vget_low_u16(w_near)), vget_low_u16(t1l16),
        vget_low_u16(w_far));
      const uint32x4_t h_bot_hi = vmlal_u16(
        vmull_u16(vget_high_u16(t0l16), vget_high_u16(w_near)), vget_high_u16(t1l16),
        vget_high_u16(w_far));

      // 纵向：out = (h_top*b_near + h_bot*b_far + (1<<21)) >> 22（vrshrq 自带该舍入）
      const uint32x4_t v_lo = vaddq_u32(
        vmulq_u32(h_top_lo, vmovl_u16(vget_low_u16(b_near))),
        vmulq_u32(h_bot_lo, vmovl_u16(vget_low_u16(b_far))));
      const uint32x4_t v_hi = vaddq_u32(
        vmulq_u32(h_top_hi, vmovl_u16(vget_high_u16(b_near))),
        vmulq_u32(h_bot_hi, vmovl_u16(vget_high_u16(b_far))));
      const uint16x8_t packed16 =
        vcombine_u16(vqmovn_u32(vrshrq_n_u32(v_lo, kTotalBits)),
                     vqmovn_u32(vrshrq_n_u32(v_hi, kTotalBits)));
      const uint8x8_t out = vqmovn_u16(packed16);

      if (valid == kB) {
        vst1_u8(D + b * kB, out);
      } else {
        alignas(8) uint8_t tmp[kB];
        vst1_u8(tmp, out);
        for (int k = 0; k < valid; ++k) D[b * kB + k] = tmp[k];
      }
    }
  }
}

#else  // 非 aarch64：neon 符号降级为标量转调（对拍工具仍可同时调两个符号）

void resize_bilinear_neon(const ResizePlane & p, const ResizeTables & t)
{
  resize_bilinear_scalar(p, t);
}

#endif  // BPU_NV12_RESIZE_NEON

void resize_bilinear(const ResizePlane & p, const ResizeTables & t)
{
#if defined(BPU_NV12_RESIZE_NEON)
  resize_bilinear_neon(p, t);
#else
  resize_bilinear_scalar(p, t);
#endif
}

}  // namespace bpu
