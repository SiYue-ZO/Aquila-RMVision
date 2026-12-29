#include "bayer_to_nv12.h"

#include <cstddef>
#include <utility>
#include <stdexcept>

#if defined(__aarch64__)
#include <arm_neon.h>
#define BPU_HAS_NEON 1
#endif

namespace bpu
{

namespace
{

// BT.601 limited range 定点系数（与 wunuo1/编码生态一致）
constexpr int YR = 66, YG = 129, YB = 25;   // Y = 16 + (66R + 129G + 25B) >> 8
constexpr int UR = -38, UG = -74, UB = 112; // U = 128 + (...) >> 8
constexpr int VR = 112, VG = -94, VB = -18; // V = 128 + (...) >> 8

inline int clamp255(int v) { return v < 0 ? 0 : (v > 255 ? 255 : v); }

}  // namespace

// ----------------------------------------------------------------------------
// 标量参考版：与 NEON 版同公式，作为验证基准与非 NEON 平台回退
// ----------------------------------------------------------------------------
void bayer_rggb_to_nv12_scalar(
  const uint8_t * bayer, uint8_t * nv12, int width, int height, bool swap_rb)
{
  const uint8_t * src0 = bayer;
  const uint8_t * src1 = bayer + width;
  uint8_t * uv = nv12 + static_cast<size_t>(width) * height;

  for (int by = 0; by < height / 2; ++by) {
    uint8_t * y_row0 = nv12 + static_cast<size_t>(2 * by) * width;
    uint8_t * y_row1 = y_row0 + width;
    uint8_t * uv_row = uv + static_cast<size_t>(by) * width;

    for (int x = 0; x < width; x += 2) {
      // 2×2 Bayer 块 [R G1; G2 B]（RGGB）；BGGR 时 R/B 角色互换
      int R = src0[x], G1 = src0[x + 1];
      int G2 = src1[x], B = src1[x + 1];
      if (swap_rb) std::swap(R, B);
      const int Gh = (G1 + G2) >> 1;

      auto ycalc = [](int r, int g, int b) {
        return clamp255(16 + ((YR * r + YG * g + YB * b) >> 8));
      };
      y_row0[x] = ycalc(R, Gh, B);     // R 像素：G 缺失用块均值
      y_row0[x + 1] = ycalc(R, G1, B); // G 像素：自身 G
      y_row1[x] = ycalc(R, G2, B);     // G 像素：自身 G
      y_row1[x + 1] = ycalc(R, Gh, B); // B 像素：G 缺失用块均值

      uv_row[x] = clamp255(128 + ((UR * R + UG * Gh + UB * B) >> 8));
      uv_row[x + 1] = clamp255(128 + ((VR * R + VG * Gh + VB * B) >> 8));
    }
    src0 += 2 * width;
    src1 += 2 * width;
  }
}

// ----------------------------------------------------------------------------
// NEON 版（aarch64 intrinsics）
// ----------------------------------------------------------------------------
#if defined(BPU_HAS_NEON)

void bayer_rggb_to_nv12_neon(
  const uint8_t * bayer, uint8_t * nv12, int width, int height, bool swap_rb)
{
  if (width % 16 != 0) {
    bayer_rggb_to_nv12_scalar(bayer, nv12, width, height, swap_rb);
    return;
  }
  uint8_t * uv = nv12 + static_cast<size_t>(width) * height;

  // 定点系数向量（swap_rb 时 R/B 系数角色互换）
  const uint16x8_t c_yr = vdupq_n_u16(swap_rb ? YB : YR);
  const uint16x8_t c_yg = vdupq_n_u16(YG);
  const uint16x8_t c_yb = vdupq_n_u16(swap_rb ? YR : YB);
  const int16x8_t c_ur = vdupq_n_s16(swap_rb ? UB : UR);
  const int16x8_t c_ub = vdupq_n_s16(swap_rb ? UR : UB);
  const int16x8_t c_vr = vdupq_n_s16(swap_rb ? VB : VR);
  const int16x8_t c_vb = vdupq_n_s16(swap_rb ? VR : VB);
  const int16x8_t c_ug = vdupq_n_s16(UG), c_vg = vdupq_n_s16(VG);
  const uint16x8_t c16 = vdupq_n_u16(16);
  const int16x8_t c128 = vdupq_n_s16(128);

  for (int by = 0; by < height / 2; ++by) {
    const uint8_t * row0 = bayer + static_cast<size_t>(2 * by) * width;
    const uint8_t * row1 = row0 + width;
    uint8_t * y_row0 = nv12 + static_cast<size_t>(2 * by) * width;
    uint8_t * y_row1 = y_row0 + width;
    uint8_t * uv_row = uv + static_cast<size_t>(by) * width;

    for (int x = 0; x < width; x += 16) {
      // vld2 解交织：row0 = R G R G ... → {R[8], G1[8]}；row1 = G B G B ... → {G2[8], B[8]}
      const uint8x8x2_t rg = vld2_u8(row0 + x);
      const uint8x8x2_t gb = vld2_u8(row1 + x);
      const uint16x8_t R = vmovl_u8(rg.val[0]);
      const uint16x8_t G1 = vmovl_u8(rg.val[1]);
      const uint16x8_t G2 = vmovl_u8(gb.val[0]);
      const uint16x8_t B = vmovl_u8(gb.val[1]);
      const uint16x8_t Gh = vhaddq_u16(G1, G2);  // (G1+G2)/2，无溢出

      // Y = 16 + (66R + 129G + 25B) >> 8，u16 中间量最大 220*255+16 < 65535，无溢出
      auto ycalc = [&](uint16x8_t g) -> uint16x8_t {
        uint16x8_t acc = vmlaq_u16(vmlaq_u16(vmulq_u16(c_yr, R), c_yg, g), c_yb, B);
        return vaddq_u16(vshrq_n_u16(acc, 8), c16);  // 范围 [16,235]，无需饱和
      };
      const uint16x8_t y00 = ycalc(Gh);  // R 像素
      const uint16x8_t y01 = ycalc(G1);  // G 像素
      const uint16x8_t y10 = ycalc(G2);  // G 像素
      const uint16x8_t y11 = ycalc(Gh);  // B 像素

      // 行内交错输出：列 2j=Y00、2j+1=Y01 → zip 后 vqmovn 打包 u8
      const uint16x8_t y0_lo = vzip1q_u16(y00, y01);
      const uint16x8_t y0_hi = vzip2q_u16(y00, y01);
      vst1_u8(y_row0 + x, vqmovn_u16(y0_lo));
      vst1_u8(y_row0 + x + 8, vqmovn_u16(y0_hi));
      const uint16x8_t y1_lo = vzip1q_u16(y10, y11);
      const uint16x8_t y1_hi = vzip2q_u16(y10, y11);
      vst1_u8(y_row1 + x, vqmovn_u16(y1_lo));
      vst1_u8(y_row1 + x + 8, vqmovn_u16(y1_hi));

      // UV：负系数用 s16（|系数|*255 最大 28560 < 32767，无溢出）
      const int16x8_t Rs = vreinterpretq_s16_u16(R);
      const int16x8_t Ghs = vreinterpretq_s16_u16(Gh);
      const int16x8_t Bs = vreinterpretq_s16_u16(B);
      const int16x8_t u_acc = vaddq_s16(c128,
        vshrq_n_s16(vaddq_s16(vaddq_s16(vmulq_s16(c_ur, Rs), vmulq_s16(c_ug, Ghs)), vmulq_s16(c_ub, Bs)), 8));
      const int16x8_t v_acc = vaddq_s16(c128,
        vshrq_n_s16(vaddq_s16(vaddq_s16(vmulq_s16(c_vr, Rs), vmulq_s16(c_vg, Ghs)), vmulq_s16(c_vb, Bs)), 8));
      // U/V 交错输出
      const int16x8_t uv_lo = vzip1q_s16(u_acc, v_acc);
      const int16x8_t uv_hi = vzip2q_s16(u_acc, v_acc);
      vst1_u8(uv_row + x, vqmovun_s16(uv_lo));
      vst1_u8(uv_row + x + 8, vqmovun_s16(uv_hi));
    }
  }
}

#else  // 非 NEON 平台：回退标量

void bayer_rggb_to_nv12_neon(
  const uint8_t * bayer, uint8_t * nv12, int width, int height, bool swap_rb)
{
  bayer_rggb_to_nv12_scalar(bayer, nv12, width, height, swap_rb);
}

#endif  // BPU_HAS_NEON

void bayer_rggb_to_nv12(const uint8_t * bayer, uint8_t * nv12, int width, int height)
{
#if defined(BPU_HAS_NEON)
  bayer_rggb_to_nv12_neon(bayer, nv12, width, height);
#else
  bayer_rggb_to_nv12_scalar(bayer, nv12, width, height);
#endif
}

void bayer_to_nv12(const uint8_t * bayer, std::size_t stride, uint8_t * nv12,
                   int width, int height, BayerPattern pattern)
{
  const int layout = static_cast<int>(pattern);
  if (!bayer || !nv12 || width < 2 || height < 2 || width % 2 || height % 2 ||
      stride < static_cast<std::size_t>(width) || layout < 1 || layout > 4)
    throw std::invalid_argument("Bayer conversion requires valid RAW8 buffers, even geometry and CFA");
  if (stride == static_cast<std::size_t>(width) && (layout == 1 || layout == 4)) {
    bayer_rggb_to_nv12_neon(bayer, nv12, width, height, layout == 4);
    return;
  }
  uint8_t * uv = nv12 + static_cast<std::size_t>(width) * height;
  // All four phases keep the original image geometry. Shifting the source by a row/column
  // would lose pixels and silently change the calibration domain.
  for (int y = 0; y < height; y += 2) {
    const auto * row0 = bayer + static_cast<std::size_t>(y) * stride;
    const auto * row1 = row0 + stride;
    for (int x = 0; x < width; x += 2) {
      const int quad[] = {row0[x], row0[x + 1], row1[x], row1[x + 1]};
      int r, b, g0, g1;
      switch (pattern) {
        case BayerPattern::RGGB: r=quad[0]; g0=quad[1]; g1=quad[2]; b=quad[3]; break;
        case BayerPattern::GBRG: g0=quad[0]; b=quad[1]; r=quad[2]; g1=quad[3]; break;
        case BayerPattern::GRBG: g0=quad[0]; r=quad[1]; b=quad[2]; g1=quad[3]; break;
        case BayerPattern::BGGR: b=quad[0]; g0=quad[1]; g1=quad[2]; r=quad[3]; break;
        default: throw std::invalid_argument("Unknown Bayer pattern");
      }
      const int gmean = (g0 + g1) / 2;
      // Green positions have their own luminance detail; red/blue sites use mean green.
      const bool green_first = layout == 2 || layout == 3;
      const int greens[] = {green_first ? g0 : gmean, green_first ? gmean : g0,
                            green_first ? gmean : g1, green_first ? g1 : gmean};
      for (int p = 0; p < 4; ++p)
        nv12[static_cast<std::size_t>(y + p/2) * width + x + p%2] =
          static_cast<uint8_t>(clamp255(16 + ((YR*r + YG*greens[p] + YB*b) >> 8)));
      const auto uv_offset = static_cast<std::size_t>(y/2) * width + x;
      uv[uv_offset] = static_cast<uint8_t>(clamp255(128 + ((UR*r + UG*gmean + UB*b) >> 8)));
      uv[uv_offset+1] = static_cast<uint8_t>(clamp255(128 + ((VR*r + VG*gmean + VB*b) >> 8)));
    }
  }
}

void bayer_to_nv12(
  const uint8_t * bayer, uint8_t * nv12, int width, int height, int bayer_layout)
{
  bayer_to_nv12(bayer, static_cast<std::size_t>(width), nv12, width, height,
                 static_cast<BayerPattern>(bayer_layout));
}

}  // namespace bpu
