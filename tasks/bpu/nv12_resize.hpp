#ifndef BPU__NV12_RESIZE_HPP
#define BPU__NV12_RESIZE_HPP

#include <cstdint>
#include <vector>

namespace bpu
{

/// 单个平面的重采样参数（Y 与 UV 各描述一次）。
/// 尺寸以「元素」为单位：Y 是像素（cn=1）；NV12 的 UV 是交织对（cn=2，src_w = 对数）。
/// ⚠ UV 必须按 cn=2 走「分通道空间插值」——若按字节图（cn=1、宽度×2）处理，
///   插值会把 U 与 V 混起来，与 cv::resize 的结果差到 ~200 LSB。
struct ResizePlane
{
  const uint8_t * src = nullptr;  // 源平面首字节
  int src_w = 0;                  // 源宽（元素数）
  int src_h = 0;                  // 源高（行数）
  int src_stride = 0;             // 源行 stride（字节）
  int cn = 1;                     // 通道数（1 = Y；2 = NV12 UV 交织对）
  uint8_t * dst = nullptr;        // 目标画布首字节
  int dst_stride = 0;             // 目标画布行 stride（字节）
  int off_x = 0;                  // 内容区左上角在目标画布内的元素偏移
  int off_y = 0;                  // 内容区左上角在目标画布内的行偏移
  int out_w = 0;                  // 内容区宽（元素）
  int out_h = 0;                  // 内容区高（行）
};

/// 预计算的重采样系数表：只与 (src_w, src_h, out_w, out_h, cn) 有关，与指针/stride 无关。
/// 生产里几何恒定 → 建一次、每帧复用（本类构造时有分配，别放进热路径）。
/// 系数与 cv::resize(INTER_LINEAR) 同款：中心对齐映射 + 11 位定点（2048），
/// 两级相乘共 22 位、只在最后做一次四舍五入（+1<<21 >>22），因此结果逐像素一致或 ≤±1 LSB。
/// 另含 NEON 用的「8 元素一块」的 gather 索引与权重（见 blocks()）。
class ResizeTables
{
public:
  ResizeTables(int src_w, int src_h, int out_w, int out_h, int cn = 1);

  bool valid() const { return valid_; }
  int src_w() const { return src_w_; }
  int src_h() const { return src_h_; }
  int out_w() const { return out_w_; }
  int out_h() const { return out_h_; }
  int cn() const { return cn_; }

  const int32_t * x0() const { return x0_.data(); }   // 每输出元素的近 tap（元素号）
  const uint16_t * xa() const { return xa_.data(); }  // 该近 tap 的「远 tap」权重（0..2048）
  const int32_t * y0() const { return y0_.data(); }   // 每输出行的上 tap 行号
  const uint16_t * ya() const { return ya_.data(); }  // 上 tap 的「远（下）行」权重

  /// NEON 用：每 8 个输出元素一块的预计算方案
  static constexpr int kBlock = 8;
  struct BlockPlan
  {
    int32_t base = 0;      // 该块第一个 tap 的源字节偏移（= x0[8b] * cn）
    uint8_t idx[4][16]{};  // 4 组 16 字节 gather 索引（相对 base；cn=1 用 [0][1]，cn=2 用 [0..3]）
                           // 顺序：t0(c0), t1(c0), t0(c1), t1(c1)
    uint16_t w_near[8]{};  // 近/远 tap 权重（u16；两者之和 = 2048）
    uint16_t w_far[8]{};
  };
  int block_count() const { return static_cast<int>(blocks_.size()); }
  const BlockPlan * blocks() const { return blocks_.data(); }

private:
  bool valid_ = false;
  int src_w_ = 0, src_h_ = 0, out_w_ = 0, out_h_ = 0, cn_ = 1;
  std::vector<int32_t> x0_, y0_;
  std::vector<uint16_t> xa_, ya_;
  std::vector<BlockPlan> blocks_;
};

/// 标量参考版（与 NEON 版同公式；用于对拍与无 NEON 平台回退）
void resize_bilinear_scalar(const ResizePlane & p, const ResizeTables & t);

/// NEON 版（aarch64 主路径）
void resize_bilinear_neon(const ResizePlane & p, const ResizeTables & t);

/// 分派：aarch64 走 NEON，其余平台回退标量
void resize_bilinear(const ResizePlane & p, const ResizeTables & t);

}  // namespace bpu

#endif  // BPU__NV12_RESIZE_HPP
