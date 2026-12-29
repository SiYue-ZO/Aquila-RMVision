#include "hb_dnn_runtime.hpp"

#include <chrono>
#include <cstring>
#include <stdexcept>

namespace bpu
{

HbDnnModel::HbDnnModel(const std::string & model_path)
{
  const char * files[] = {model_path.c_str()};
  if (hbDNNInitializeFromFiles(&packed_handle_, files, 1) != 0) {
    throw std::runtime_error("hbDNNInitializeFromFiles failed: " + model_path);
  }
  const char ** names = nullptr;
  int32_t name_count = 0;
  if (hbDNNGetModelNameList(&names, &name_count, packed_handle_) != 0 || name_count < 1) {
    hbDNNRelease(packed_handle_);
    packed_handle_ = nullptr;
    throw std::runtime_error("hbDNNGetModelNameList failed");
  }
  if (hbDNNGetModelHandle(&dnn_handle_, packed_handle_, names[0]) != 0) {
    const auto failed_name = std::string(names[0]);
    hbDNNRelease(packed_handle_);
    packed_handle_ = nullptr;
    throw std::runtime_error("hbDNNGetModelHandle failed: " + failed_name);
  }
  if (hbDNNGetInputTensorProperties(&input_props_, dnn_handle_, 0) != 0) {
    hbDNNRelease(packed_handle_);
    packed_handle_ = nullptr;
    throw std::runtime_error("hbDNNGetInputTensorProperties failed");
  }
  if (input_props_.tensorType != HB_DNN_IMG_TYPE_NV12 &&
      input_props_.tensorType != HB_DNN_IMG_TYPE_NV12_SEPARATE) {
    hbDNNRelease(packed_handle_);
    packed_handle_ = nullptr;
    throw std::runtime_error("model input is not NV12 (reconvert with input_type_rt: nv12)");
  }
  // NV12: validShape {N, (H*3/2 对齐), W, ...}，由地平线工具链约定
  input_h_ = input_props_.validShape.dimensionSize[2] > 0 ? input_props_.validShape.dimensionSize[2]
                                                          : input_props_.validShape.dimensionSize[1];
  input_w_ = input_props_.validShape.dimensionSize[3] > 0 ? input_props_.validShape.dimensionSize[3]
                                                          : input_props_.validShape.dimensionSize[2];
  if (input_w_ <= 0 || input_h_ <= 0) {
    hbDNNRelease(packed_handle_);
    packed_handle_ = nullptr;
    throw std::runtime_error("cannot parse model input width/height from validShape");
  }

  int32_t out_count = 0;
  if (hbDNNGetOutputCount(&out_count, dnn_handle_) != 0 || out_count < 1 || out_count > 32) {
    hbDNNRelease(packed_handle_);
    packed_handle_ = nullptr;
    throw std::runtime_error("cannot query valid BPU output count");
  }
  output_count_ = static_cast<int>(out_count);

  // 双组输出分配，RAII 回滚：任何失败释放已分配 ION 与 packed handle 后再抛出
  try {
    for (int slot = 0; slot < 2; ++slot) {
      if (allocOutputGroup(slot) != 0) {
        throw std::runtime_error("output group alloc failed");
      }
    }
  } catch (...) {
    for (auto & group : outputs_) {
      for (auto & t : group) hbSysFreeMem(&t.sysMem[0]);
      group.clear();
    }
    hbDNNRelease(packed_handle_);
    packed_handle_ = nullptr;
    throw;
  }
}

int HbDnnModel::allocOutputGroup(int slot)
{
  outputs_[slot].resize(output_count_);
  int allocated = 0;
  for (int32_t i = 0; i < output_count_; ++i, ++allocated) {
    if (hbDNNGetOutputTensorProperties(&outputs_[slot][i].properties, dnn_handle_, i) != 0) {
      // 回收本组已分配后报错（调用方 RAII 兜底其它资源）
      for (int k = 0; k < allocated; ++k) hbSysFreeMem(&outputs_[slot][k].sysMem[0]);
      outputs_[slot].clear();
      return -1;
    }
    // cacheable 内存：CPU 读取输出走 cache（noncacheable ION 逐 cache line 读极慢），
    // DMA 一致性由 wait()（INVALIDATE）与 submit()（输入 CLEAN）维护
    if (hbSysAllocCachedMem(
          &outputs_[slot][i].sysMem[0],
          static_cast<uint32_t>(outputs_[slot][i].properties.alignedByteSize)) != 0) {
      for (int k = 0; k < allocated; ++k) hbSysFreeMem(&outputs_[slot][k].sysMem[0]);
      outputs_[slot].clear();
      return -1;
    }
  }
  return 0;
}

HbDnnModel::~HbDnnModel()
{
  // 在飞任务尽力回收（避免 ION 被任务占用而无法释放）
  if (in_flight_ && task_) {
    hbDNNWaitTaskDone(task_, 100);
    // A failed release may leave DMA active. Keep its allocations alive until process exit.
    if (hbDNNReleaseTask(task_) != 0) return;
    task_ = nullptr;
    in_flight_ = false;
  }
  for (auto & group : outputs_) {
    for (auto & t : group) hbSysFreeMem(&t.sysMem[0]);
    group.clear();
  }
  if (input_alloced_) hbSysFreeMem(&input_.sysMem[0]);
  // dnn_handle_ 由 packed_handle_ 派生，仅释放 packed（二次释放会报 null delegation）
  if (packed_handle_) hbDNNRelease(packed_handle_);
}

size_t HbDnnModel::allocInput()
{
  if (input_alloced_) return static_cast<size_t>(input_props_.alignedByteSize);
  // cacheable：CPU 写入（memcpy）走 cache，submit() 内 CACHE_CLEAN 后供 BPU DMA 读取
  if (hbSysAllocCachedMem(&input_.sysMem[0], static_cast<uint32_t>(input_props_.alignedByteSize)) !=
      0) {
    throw std::runtime_error("hbSysAllocCachedMem(input) failed");
  }
  input_.properties = input_props_;
  input_alloced_ = true;
  return static_cast<size_t>(input_props_.alignedByteSize);
}

bool HbDnnModel::copyInput(const uint8_t * nv12)
{
  // 拷入：源 stride=width，目标按模型对齐布局逐平面重排
  const int src_w = input_w_, src_h = input_h_;
  const size_t plain_size = static_cast<size_t>(src_w) * src_h * 3 / 2;
  auto * dst = static_cast<uint8_t *>(input_.sysMem[0].virAddr);

  if (static_cast<size_t>(input_props_.alignedByteSize) == plain_size) {
    // 无对齐 padding（NV12 pyramid 输入源常见，stride 全 0）：整块直拷
    std::memcpy(dst, nv12, plain_size);
  } else {
    // 带对齐 padding：Y 平面逐行 + UV 平面偏移按 stride 对齐行数
    const auto & shape = input_props_.alignedShape;
    const int dst_w = (shape.dimensionSize[3] > 0) ? shape.dimensionSize[3]
                                                   : shape.dimensionSize[2];
    const int aligned_y_rows =
      (input_props_.stride[1] > 0) ? input_props_.stride[1] / dst_w : src_h;
    const uint8_t * uv_src = nv12 + static_cast<size_t>(src_w) * src_h;
    uint8_t * uv_dst = dst + static_cast<size_t>(dst_w) * aligned_y_rows;
    for (int y = 0; y < src_h; ++y) {
      std::memcpy(
        dst + static_cast<size_t>(y) * dst_w, nv12 + static_cast<size_t>(y) * src_w, src_w);
    }
    for (int y = 0; y < src_h / 2; ++y) {
      std::memcpy(
        uv_dst + static_cast<size_t>(y) * dst_w, uv_src + static_cast<size_t>(y) * src_w, src_w);
    }
  }
  // CLEAN 失败 → 输入对 BPU 不可见，必须报 FAULTED
  return hbSysFlushMem(&input_.sysMem[0], HB_SYS_MEM_CACHE_CLEAN) == 0;
}

HbStatus HbDnnModel::releaseInFlight()
{
  if (hbDNNReleaseTask(task_) != 0) {
    // 释放失败：任务可能仍占用 ION，保留资源所有权，进入 FAULTED（进程级恢复）
    faulted_ = true;
    return HbStatus::FAULTED;
  }
  in_flight_ = false;
  task_ = nullptr;
  return HbStatus::OK;
}

HbStatus HbDnnModel::submit(const uint8_t * nv12)
{
  if (faulted_) return HbStatus::FAULTED;
  if (!nv12) return HbStatus::INVALID;
  if (in_flight_) return HbStatus::BUSY;
  if (!input_alloced_) allocInput();

  const auto t_handoff0 = std::chrono::steady_clock::now();
  if (!copyInput(nv12)) { faulted_ = true; return HbStatus::FAULTED; }

  // 提交到当前 slot 的输出组（指针数组按 slot 持久缓存，活到任务完成）
  auto & ptrs = out_ptr_cache_[flying_slot_];
  ptrs.resize(output_count_);
  for (int i = 0; i < output_count_; ++i) ptrs[i] = &outputs_[flying_slot_][i];
  hbDNNTensor ** out_ptrs = ptrs.data();
  hbDNNInferCtrlParam ctrl{};
  if (hbDNNInfer(&task_, const_cast<hbDNNTensor **>(out_ptrs), &input_, dnn_handle_, &ctrl) != 0) {
    if (task_) {
      in_flight_ = true;
      if (releaseInFlight() != HbStatus::OK) return HbStatus::FAULTED;
    }
    return HbStatus::SUBMIT_FAILED;
  }
  last_handoff_ms_ = std::chrono::duration<double, std::milli>(
                       std::chrono::steady_clock::now() - t_handoff0)
                       .count();
  in_flight_ = true;
  return HbStatus::OK;
}

HbStatus HbDnnModel::wait(int timeout_ms, int & completed_slot)
{
  if (faulted_) return HbStatus::FAULTED;
  if (!in_flight_ || task_ == nullptr) return HbStatus::INVALID;
  if (timeout_ms <= 0) return HbStatus::INVALID;  // wait(0) 为无限等待，禁用作非阻塞查询

  // 有限超时：BPU 异常时不得永久阻塞实时主循环
  if (hbDNNWaitTaskDone(task_, timeout_ms) != 0) {
    // 超时：任务可能仍在执行，先尝试释放；ReleaseTask 失败 → FAULTED 保留资源
    const HbStatus st = releaseInFlight();
    faulted_ = true;
    return st == HbStatus::OK ? HbStatus::FAULTED : st;  // 超时本身视为失败
  }

  const HbStatus st = releaseInFlight();
  if (st != HbStatus::OK) return st;

  // INVALIDATE 完成组（返回值检查）
  for (auto & t : outputs_[flying_slot_]) {
    if (hbSysFlushMem(&t.sysMem[0], HB_SYS_MEM_CACHE_INVALIDATE) != 0) {
      faulted_ = true;
      return HbStatus::FAULTED;
    }
  }
  done_slot_ = flying_slot_;
  completed_slot = done_slot_;
  flying_slot_ = (flying_slot_ + 1) % 2;  // 翻转，下轮 submit 用另一组
  return HbStatus::OK;
}

const hbDNNTensor * HbDnnModel::outputs(int slot) const
{
  return outputs_[slot].data();
}

bool HbDnnModel::infer(const uint8_t * nv12)
{
  if (submit(nv12) != HbStatus::OK) return false;
  int slot = 0;
  if (wait(5000, slot) != HbStatus::OK) return false;
  return true;
}

}  // namespace bpu
