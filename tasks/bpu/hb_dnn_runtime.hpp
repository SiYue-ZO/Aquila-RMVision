#ifndef BPU__HB_DNN_RUNTIME_HPP_
#define BPU__HB_DNN_RUNTIME_HPP_

#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include <dnn/hb_dnn.h>
#include <dnn/hb_sys.h>

namespace bpu
{

/// 运行时操作状态（v3 异步流水）
enum class HbStatus
{
  OK,             // 成功
  BUSY,           // 已有在飞任务（submit 拒绝；调用方应先 wait）
  INVALID,        // 参数/状态非法（如 wait(timeout<=0)、无在飞任务时 wait）
  SUBMIT_FAILED,  // hbDNNInfer 提交被拒（任务未入队，资源未占用，可重试）
  FAULTED         // 故障态（ReleaseTask/flush 失败）：拒绝新提交，需进程级恢复
};

/// hbDNN 模型运行时封装：模型加载、NV12 输入 ION、双组输出交替、单飞异步推理
///
/// 流水约定（免锁，单线程交错调用）：
///   submit(N)   拷入输入 + 提交到输出组 N%2，立即返回（要求当前无在飞任务）
///   wait(t>0)   等待在飞任务 + ReleaseTask 校验 + INVALIDATE 输出组，返回完成 slot
///   infer(nv12) submit + wait 同步组合（兼容既有调用者，固定用 slot 0）
///
/// 故障语义：ReleaseTask 或 cache flush 失败 → FAULTED，保留全部资源所有权
///（禁止新提交、禁止释放可能仍被任务占用的 ION），由进程级恢复处理。
/// 非线程安全：单推理线程使用（多路请各建实例）。
class HbDnnModel
{
public:
  explicit HbDnnModel(const std::string & model_path);
  ~HbDnnModel();
  HbDnnModel(const HbDnnModel &) = delete;
  HbDnnModel & operator=(const HbDnnModel &) = delete;

  /// 为 NV12 输入分配 ION 内存（尺寸按模型 alignedShape），返回实际分配字节数
  size_t allocInput();

  /// 异步提交：拷入 NV12（按模型 stride 重排）→ CLEAN → hbDNNInfer（提交即返回）
  /// 要求当前无在飞任务，否则返回 BUSY；FAULTED 态拒绝提交
  HbStatus submit(const uint8_t * nv12);

  /// 等待在飞任务完成：WaitTaskDone(timeout>0) → ReleaseTask 校验 → INVALIDATE 完成组
  /// 返回 OK 时 outputs(completed_slot) 可读；FAULTED 时保留资源、进程级恢复
  HbStatus wait(int timeout_ms, int & completed_slot);

  /// 同步组合：submit + wait（兼容既有调用者；完成后 outputs(0) 可读）
  bool infer(const uint8_t * nv12);

  /// 指定输出组的 tensor 数组（wait/infer 成功后有效）
  const hbDNNTensor * outputs(int slot) const;
  int outputCount() const { return output_count_; }
  /// 最近一次成功完成的输出组（wait 返回 OK 后与 completed_slot 一致）
  int doneSlot() const { return done_slot_; }
  /// 最近一次主机交接耗时 ms（wait 返回 → 拷入+CLEAN+hbDNNInfer 返回；评审定义⑥）
  double lastHandoffMs() const { return last_handoff_ms_; }

  /// 模型输入的宽高
  int inputW() const { return input_w_; }
  int inputH() const { return input_h_; }
  const hbDNNTensorProperties & inputProps() const { return input_props_; }

private:
  int allocOutputGroup(int slot);       // 0 成功；失败回收该组已分配并返回 -1
  bool copyInput(const uint8_t * nv12);  // 拷入 + CLEAN（含返回值检查）
  HbStatus releaseInFlight();            // ReleaseTask 校验；失败置 FAULTED

  hbPackedDNNHandle_t packed_handle_ = nullptr;
  hbDNNHandle_t dnn_handle_ = nullptr;
  hbDNNTensorProperties input_props_{};
  hbDNNTensor input_{};
  std::array<std::vector<hbDNNTensor>, 2> outputs_;       // 双组输出（slot 交替）
  std::array<std::vector<hbDNNTensor *>, 2> out_ptr_cache_;  // hbDNNInfer 的输出指针数组（需活到任务完成）
  bool input_alloced_ = false;
  int input_w_ = 0, input_h_ = 0;
  int output_count_ = 0;

  // 单飞状态机
  bool in_flight_ = false;
  bool faulted_ = false;
  int flying_slot_ = 0;  // 在飞任务使用的输出组
  int done_slot_ = 0;    // 最近一次成功完成的输出组
  hbDNNTaskHandle_t task_ = nullptr;
  double last_handoff_ms_ = 0.0;  // 主机交接耗时（wait 返回 → Infer 返回）
};

}  // namespace bpu

#endif  // BPU__HB_DNN_RUNTIME_HPP_
