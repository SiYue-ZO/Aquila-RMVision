#ifndef TOOLS__WEB_ENCODER_HPP_
#define TOOLS__WEB_ENCODER_HPP_

// Web MJPEG 编码后端：VPU（sp_codec，SP_WITH_SPCDEV 时编入）优先，CPU 单线程兜底。
//
// 线程模型：DebugServer 的单一预览生产者拥有编码器，所有连接复用已编码 JPEG。
// encode() 只在该生产者线程调用，无内部锁。
//
// TBB 纪律（docs/pitfalls/runtime_constraints.md）：主循环的 ThreadScope 每帧
// 切 cv::setNumThreads(1↔4)，Web 线程此刻若跑任何进入 parallel_for 的 OpenCV 算子就是
// use-after-free（实测有目标 + Web 开必现 SIGSEGV）。因此本文件约束：
//   - CPU 路径的 NV12→BGR 是自写标量实现（不用 cv::cvtColor，它对 1.3MP 走 TBB parallel_for）；
//   - cv::imencode 走 libjpeg-turbo，单线程，安全。
// VPU 路径则完全离开 CPU 像素域（sp_codec 只吃 NV12，稀疏叠绘由调用方在 Y/UV 平面完成）。

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>

#include <algorithm>
#include <chrono>
#include <cstdint>  // ⚠ 必须早于 <sp_codec.h>：厂商头用了 int32_t 却没自己 include（板端实测编译报错）
#include <cstdio>
#include <cstring>
#include <memory>
#include <thread>
#include <utility>
#include <vector>

#if defined(SP_WITH_SPCDEV)
#include <sp_codec.h>
#include <hb_mem_mgr.h>
#endif

namespace tools
{

/// 单线程 NV12→BGR（BT.601 有限范围定点，系数对齐 cv::COLOR_YUV2BGR_NV12）。
/// Web 线程专用自由函数：任何想拿 BGR 的地方（编码兜底、小 ROI 诊断）都走这里，
/// 不要用 cv::cvtColor——它对大张量走 TBB parallel_for，与主循环 ThreadScope 切
/// setNumThreads 撞 use-after-free（docs/pitfalls/runtime_constraints.md）。
/// 行距显式传入，全幅与 ROI 子区域通用。
inline void nv12ToBgr(
  const uchar * y, int y_step, const uchar * uv, int uv_step, uchar * bgr, int bgr_step, int w,
  int h)
{
  constexpr int C_Y = 76284, C_RV = 104595, C_GU = 25643, C_GV = 53342, C_BU = 132252;
  for (int cy = 0; cy < h / 2; ++cy) {
    const uchar * yrow0 = y + 2 * cy * static_cast<size_t>(y_step);
    const uchar * yrow1 = yrow0 + y_step;
    const uchar * uvrow = uv + cy * static_cast<size_t>(uv_step);
    uchar * rgb_row0 = bgr + 2 * cy * static_cast<size_t>(bgr_step);
    uchar * rgb_row1 = rgb_row0 + bgr_step;
    for (int cx = 0; cx < w / 2; ++cx) {
      const int u = uvrow[2 * cx] - 128;
      const int v = uvrow[2 * cx + 1] - 128;
      const int add_r = C_RV * v, add_g = -(C_GU * u + C_GV * v), add_b = C_BU * u;
      for (int k = 0; k < 2; ++k) {
        const uchar * yrow = k == 0 ? yrow0 : yrow1;
        uchar * dst = k == 0 ? rgb_row0 : rgb_row1;
        for (int i = 0; i < 2; ++i) {
          const int yy = C_Y * (yrow[2 * cx + i] - 16) + (1 << 15);
          dst[3 * (2 * cx + i) + 2] = cv::saturate_cast<uchar>((yy + add_r) >> 16);
          dst[3 * (2 * cx + i) + 1] = cv::saturate_cast<uchar>((yy + add_g) >> 16);
          dst[3 * (2 * cx + i)] = cv::saturate_cast<uchar>((yy + add_b) >> 16);
        }
      }
    }
  }
}

/// 全幅便利封装（CPU 兜底编码器用）
inline void nv12FrameToBgr(const cv::Mat & nv12, cv::Mat & bgr)
{
  const int w = nv12.cols, h = nv12.rows / 3 * 2;
  bgr.create(h, w, CV_8UC3);
  nv12ToBgr(nv12.data, w, nv12.data + static_cast<size_t>(w) * h, w, bgr.data, w * 3, w, h);
}

/// ROI 便利封装（Web corner 面板回退分支等小区域用）。roi 须偶对齐且在图内（alignedRoi 产出）。
inline void nv12RoiToBgr(const cv::Mat & nv12, const cv::Rect & roi, cv::Mat & bgr)
{
  const int W = nv12.cols, H = nv12.rows / 3 * 2;
  bgr.create(roi.height, roi.width, CV_8UC3);
  nv12ToBgr(
    nv12.data + roi.y * static_cast<size_t>(W) + roi.x, W,
    nv12.data + static_cast<size_t>(W) * H + (roi.y / 2) * static_cast<size_t>(W) + roi.x, W,
    bgr.data, roi.width * 3, roi.width, roi.height);
}

/// 编码器接口：输入连续 NV12（单平面 CV_8UC1，rows = h*3/2，允许已叠绘），
/// 输出 JPEG 字节。失败返回 false，由唯一预览生产者处理回退。
class WebJpegEncoder
{
public:
  virtual ~WebJpegEncoder() = default;
  virtual bool encode(const cv::Mat & nv12, std::vector<uchar> & out) = 0;
};

#if defined(SP_WITH_SPCDEV)
/// VPU MJPEG 的 sp_codec + hbmem ION 生命周期。
///
/// 共同契约（板端实测，不是推测）：
///   - 输入必须是 **hbmem ION 物理连续内存**：VPU 直接 DMA，喂普通 malloc 堆指针必崩
///     （实测 SIGSEGV 于 vp_codec_set_input，见 docs/operations/runbooks/rdk_cross_build.md）；
///   - 输入必须是 NV12 单平面（Y 后紧随 UV，w*h*3/2 紧排），宽高 16 对齐
///     （640x512 / 1280x1024 均满足）；
///   - 写完需 hb_mem_flush_buf_with_vaddr 刷 cache 再触发编码（口径对齐官方样例
///     board:/app/multimedia_samples/sample_codec）；
///   - 析构顺序按 stop → free ION → release module（"先停编码器、再还缓冲、最后拆模块"）。
///     ⚠ 这条路径**总会**打印一行 `hb_mem_free_buf: Memory module is not found`，属**既有现象**
///     而非本次引入：A/B 实测（2026-09-15）既有 MJPEG 路径同样就这一行，换释放顺序也一样，
///     ION 缓冲由进程退出回收 ⇒ 不影响功能，不要为它折腾释放顺序。
class VpuEncoderBase : public WebJpegEncoder
{
public:
  ~VpuEncoderBase() override
  {
    if (mod_ != nullptr) sp_stop_encode(mod_);  // 先停编码器（释放对输入 buffer 的引用）
    if (ion_) {
      // 再还 ION（该调用会打一行 "Memory module is not found"，为既有现象，见类注释）
      hb_mem_free_buf(iobuf_.fd);
      ion_ = false;
    }
    if (mod_ != nullptr) {
      sp_release_encoder_module(mod_);
      mod_ = nullptr;
    }
  }

  bool encode(const cv::Mat & nv12, std::vector<uchar> & out) override
  {
    const int ysize = (nv12.rows / 3 * 2) * nv12.cols;
    const int size = ysize * 3 / 2;
    if (nv12.data == nullptr || !ion_ || !nv12.isContinuous() || nv12.cols != w_ ||
        nv12.rows != h_ * 3 / 2) return false;
    // 叠绘帧 → 连续 ION 缓冲（Y 后紧随 UV，与 sp_codec 的 ptr+size 契约一致）→ flush → DMA
    std::memcpy(iobuf_.virt_addr, nv12.data, static_cast<size_t>(size));
    hb_mem_flush_buf_with_vaddr(reinterpret_cast<uint64_t>(iobuf_.virt_addr), size);
    if (sp_encoder_set_frame(mod_, reinterpret_cast<char *>(iobuf_.virt_addr), size) != 0)
      return false;
    // sp_encoder_get_stream 返回码流字节数（失败 ≤0）。正常同步一次即出；失败按 1ms
    // 有界重试兜底潜在的非阻塞语义，避免死等
    for (int retry = 0; retry < 20; ++retry) {
      const int n = sp_encoder_get_stream(mod_, reinterpret_cast<char *>(stream_.data()));
      if (n > 0 && static_cast<size_t>(n) <= stream_.size()) {
        out.assign(stream_.data(), stream_.data() + n);
        return true;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    return false;
  }

protected:
  VpuEncoderBase(int type, int bitrate, int w, int h, int chn)
  : w_(w), h_(h), stream_(static_cast<size_t>(w) * h * 2)  // 码流上界冗余一倍
  {
    if (w % 16 != 0 || h % 16 != 0) return;  // X5 要求宽高 16 对齐
    // bitrate 口径：厂商 codec_config.ini 里 1080p30 用 bit_rate=8192 ⇒ 按 kbps 收敛到
    // [512, 16384]。⚠ 实测（2026-09-15 vpu_h264_smoke，640x512@30 合成图）：它**不是**
    // CBR 目标码率——请求 2000 实测 246 kbps、请求 4000 实测 223 kbps，更像固定 QP；
    // 真要目标码率/低延迟参数得上厂商 struct API（sample_codec 的 gop_preset_idx /
    // decoding_refresh_type）。
    const int bits = std::min(16384, std::max(512, bitrate));
    mod_ = sp_init_encoder_module();
    if (mod_ == nullptr) return;
    if (sp_start_encode(mod_, chn, type, w, h, bits) != 0) {
      sp_release_encoder_module(mod_);
      mod_ = nullptr;
      return;
    }
    if (!allocIon()) {
      // 同析构顺序：stop → free（allocIon 失败时 ion_ 仍为 false）→ release
      sp_stop_encode(mod_);
      sp_release_encoder_module(mod_);
      mod_ = nullptr;
      return;
    }
    ready_ = true;
  }

  bool ready() const { return ready_; }

private:
  /// 分配单块连续 NV12 ION 缓冲（w*h*3/2 紧排）
  bool allocIon()
  {
    const int64_t flags =
      HB_MEM_USAGE_CPU_READ_OFTEN | HB_MEM_USAGE_CPU_WRITE_OFTEN | HB_MEM_USAGE_CACHED;
    if (hb_mem_alloc_com_buf(static_cast<uint64_t>(w_) * h_ * 3 / 2, flags, &iobuf_) < 0)
      return false;
    if (iobuf_.virt_addr == nullptr || iobuf_.size < static_cast<uint64_t>(w_) * h_ * 3 / 2)
      return false;
    ion_ = true;
    return true;
  }

  void * mod_ = nullptr;
  int w_ = 0, h_ = 0;
  hb_mem_common_buf_t iobuf_{};
  bool ion_ = false;
  bool ready_ = false;
  std::vector<char> stream_;
};

/// VPU MJPEG（`:8315` 等 HTTP 推流用）：NV12 → JPEG 字节。
/// 由唯一预览生产者持有，失败后退回单一 CPU 编码器。
class VpuJpegEncoder final : public VpuEncoderBase
{
public:
  /// bitrate 见基类注释；初始化失败返回 null，由调用方回退 CPU。
  static std::unique_ptr<VpuJpegEncoder> tryCreate(int bitrate, int w, int h, int chn)
  {
    auto enc = std::unique_ptr<VpuJpegEncoder>(new VpuJpegEncoder(bitrate, w, h, chn));
    return enc->ready() ? std::move(enc) : nullptr;
  }

private:
  VpuJpegEncoder(int bitrate, int w, int h, int chn)
  : VpuEncoderBase(SP_ENCODER_MJPEG, bitrate, w, h, chn)
  {
  }
};

#endif

/// CPU 兜底：自写单线程 NV12→BGR + imencode。
/// 有意不用 cv::cvtColor——那会在 Web 线程触发 TBB parallel_for（见文件头纪律）。
class CpuJpegEncoder : public WebJpegEncoder
{
public:
  CpuJpegEncoder(int jpeg_quality, int w, int h) : quality_(jpeg_quality), bgr_(h, w, CV_8UC3) {}

  bool encode(const cv::Mat & nv12, std::vector<uchar> & jpeg) override
  {
    const int w = bgr_.cols, h = bgr_.rows;
    if (nv12.data == nullptr || !nv12.isContinuous() || nv12.cols != w || nv12.rows != h * 3 / 2) return false;
    nv12FrameToBgr(nv12, bgr_);
    const std::vector<int> params = {cv::IMWRITE_JPEG_QUALITY, quality_};
    return cv::imencode(".jpg", bgr_, jpeg, params);
  }

private:
  int quality_;
  cv::Mat bgr_;  // 复用缓冲，避免每帧分配
};

/// 后端选择工厂：prefer_vpu 且编译期可用且初始化成功 → VPU；否则 CPU（永不返回 null）。
/// chn：sp_codec 通道号；DebugServer 仅使用一个生产者和一个编码通道。
inline std::unique_ptr<WebJpegEncoder> createWebJpegEncoder(
  bool prefer_vpu, int jpeg_quality, int vpu_bitrate, int w, int h, int chn = 0)
{
#if defined(SP_WITH_SPCDEV)
  if (prefer_vpu) {
    if (auto enc = VpuJpegEncoder::tryCreate(vpu_bitrate, w, h, chn)) {
      std::printf("[web] encoder=vpu (sp MJPEG %dx%d bits=%d chn=%d)\n", w, h, vpu_bitrate, chn);
      std::fflush(stdout);
      return enc;
    }
    std::printf("[web] VPU MJPEG init failed (%dx%d chn=%d) -> CPU fallback\n", w, h, chn);
    std::fflush(stdout);
  }
#else
  (void)prefer_vpu;
  (void)vpu_bitrate;
  (void)chn;
#endif
  std::printf("[web] encoder=cpu (single-thread NV12->BGR + imencode q%d)\n", jpeg_quality);
  std::fflush(stdout);
  return std::make_unique<CpuJpegEncoder>(jpeg_quality, w, h);
}

}  // namespace tools

#endif  // TOOLS__WEB_ENCODER_HPP_
