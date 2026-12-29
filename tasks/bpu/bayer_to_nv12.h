#ifndef BPU__BAYER_TO_NV12_HPP
#define BPU__BAYER_TO_NV12_HPP

#include <cstddef>
#include <cstdint>

namespace bpu
{
/// Device-independent top-left 2x2 CFA layout. Drivers must map vendor values explicitly.
enum class BayerPattern { RGGB = 1, GBRG = 2, GRBG = 3, BGGR = 4 };

/// Convert even-sized RAW8, allowing padded source rows. Destination is packed NV12.
/// Throws invalid_argument for null buffers, unsupported CFA or invalid geometry.
void bayer_to_nv12(const uint8_t * bayer, std::size_t source_stride, uint8_t * nv12,
                   int width, int height, BayerPattern pattern);


// ============================================================================
// 单趟 Bayer RGGB RAW8 → NV12 (BT.601 limited range) 转换
//
// 算法（块内近似，NEON 友好）：
//   对每个 2×2 Bayer 块 [R G1; G2 B]：
//     - Y 平面逐像素：Y = 16 + (66*R + 129*G + 25*B) >> 8
//       其中 G 取该像素自身的 G（G 像素）或块内两 G 均值（R/B 像素），
//       R/B 用块代表色 —— 亮度细节由 G 通道（权重 0.5+）像素级保留
//     - UV 平面每块一组：U = 128 + (-38*R - 74*Gh + 112*B) >> 8
//                        V = 128 + (112*R - 94*Gh - 18*B) >> 8
//   局限：R/B 分量为块级近似（等效于色度半分辨率的固有限制），纹理边缘
//   与完整双线性去马赛克存在色度偏差；对识别器输入（Y 主导）影响可忽略。
//
// 输入要求：width/height 为偶数（相机 ROI 保证）；bayer 连续存储，stride=width
// 输出布局：NV12 = Y 平面 (w*h) + UV 交错平面 (w*h/2)，stride=width
// ============================================================================

// NEON 版（aarch64，主路径）；swap_rb=true 时 R/B 通道角色互换（用于 BGGR 排布）
void bayer_rggb_to_nv12_neon(
  const uint8_t * bayer, uint8_t * nv12, int width, int height, bool swap_rb = false);

// 标量参考版（与 NEON 同公式；用于验证比对与非 NEON 平台回退）
void bayer_rggb_to_nv12_scalar(
  const uint8_t * bayer, uint8_t * nv12, int width, int height, bool swap_rb = false);

// 分发入口：aarch64 上走 NEON，其余走标量
void bayer_rggb_to_nv12(const uint8_t * bayer, uint8_t * nv12, int width, int height);

// Packed-row compatibility entry point. Layout values follow BayerPattern, not SDK enums.
void bayer_to_nv12(
  const uint8_t * bayer, uint8_t * nv12, int width, int height, int bayer_layout);

// ---------------------------------------------------------------------------
// Bayer 排布归一化：任意 CFA 排布经 (dy,dx) 像素偏移后都可按 RGGB 读取
//   RGGB(1)→(0,0)  GBRG(2)→(1,0)  GRBG(3)→(0,1)  BGGR(4)→(1,1)
//   （独立公共约定；驱动负责映射厂商格式）
// flipped: 相机 180° 翻转后排布对角互换（RGGB↔BGGR、GBRG↔GRBG）
// 调用方式：bayer_to_nv12(raw + dy*width + dx, nv12, width-dx, height-dy, ...)
// ---------------------------------------------------------------------------
inline void bayer_rggb_offset(int bayer_layout, bool flipped, int & dy, int & dx)
{
  int layout = bayer_layout;
  if (flipped) {
    switch (layout) {
      case 1: layout = 4; break;  // RGGB -> BGGR
      case 4: layout = 1; break;  // BGGR -> RGGB
      case 2: layout = 3; break;  // GBRG -> GRBG
      case 3: layout = 2; break;  // GRBG -> GBRG
      default: break;
    }
  }
  switch (layout) {
    case 2: dy = 1; dx = 0; break;  // GBRG
    case 3: dy = 0; dx = 1; break;  // GRBG
    case 4: dy = 1; dx = 1; break;  // BGGR
    default: dy = 0; dx = 0; break;  // RGGB / NONE
  }
}

}  // namespace bpu

#endif  // BPU__BAYER_TO_NV12_HPP
