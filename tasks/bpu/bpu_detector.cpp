// SZU2026 Infantry BPU inference and CPU decoding.
#include "bpu_detector.hpp"
#include "bayer_image.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <cstdlib>
#include <cstdio>
#include <numeric>
#include "nms.hpp"
#include <stdexcept>
#include <utility>

#include "tools/yaml.hpp"

namespace bpu
{

using auto_aim::Armor;
using auto_aim::ArmorName;
using auto_aim::ArmorType;

namespace
{

// 深大 2026 Infantry v8n（szu2026_infantry_B_splitout_nv12）解码常量表
// 来源：上游 V8_21InfantryPostProcessor（postprocess/network_postprocess.cpp @ ccb5dfe0）
//       + 本地 host FP32 基准与板端 dump 对拍实测
// 输出布局：3 头 F32，每通道**连续存 6300 个候选**（板端 stride=(C*6300*4,25200,4,4) 印证）
// ---------------------------------------------------------------------------
constexpr int kSzuAnchors = 6300;  // 4800(s8,60x80) + 1200(s16,30x40) + 300(s32,15x20) [已验证]
constexpr int kSzuColorNum = 4;  // [0..3] argmax：0=蓝 1=红 2=白 3=紫  [已验证：上游 m_color_names]
constexpr int kSzuClsNum = 9;    // [4..12] conf = max(...)，无独立 objectness  [已验证：上游]
constexpr int kSzuKptNum = 4;    // [13..20] 4 角点 x(x,y)，已是网络输入图绝对坐标

// 四点原序 -> 本工程约定 [左上, 右上, 右下, 左下]
// 实测依据（host FP32 基准在 pos_0000/0007/0010 三个匹配目标上 3/3 一致）：
//   原序 = [左上, 左下, 右下, 右上]，固定置换
constexpr int kSzuKptPerm[4] = {0, 3, 2, 1};

// 颜色：模型 0=蓝 1=红 2=白 3=紫 -> Armor color_id（0=blue, 1=red）；-1 = 本路径丢弃
// 依据：上游对紫色直接 continue，对白色需 5 帧历史同类别同色且外接矩形 IoU>0.3 才输出，
//       本检测器默认无状态解码，故白/紫一律丢弃并在 debug 中计数。
//
// 【2026-09-10 实测复核】通道序 0=蓝 / 1=红 **已用实拍帧证实**（logs/szu2026/in +
// dump 的 4 帧模型原始输出）：pos_0000 目标 color=[0.861, 0.000, 0.000, 0.000]（蓝板），
// pos_0003/0007/0010 目标 color=[0.000, 0.893~0.913, 0.000, 0.000]（红板），margin 0.86~0.91。
// 另用 Web 录制帧（logs/szu2026/stream*.bin 共 304 帧）交叉验证：全部 RED 标注的框内
// 真实灯条亮部均为 R 主导（如 BGR=(20,29,80)）。⇒ 板端"晃动时蓝被判红"**不是通道序问题**，
// 而是运动模糊下颜色头置信度塌缩、逐 anchor 裸 argmax 跳变（详见
// docs/reference/camera_and_model.md）。
constexpr int kSzuColorMap[kSzuColorNum] = {0, 1, -1, -1};

// 颜色头通道语义（与 kSzuColorMap 同源，供取证/兜底逻辑按名引用，避免散落魔数）
constexpr int kSzuChBlue = 0;
constexpr int kSzuChRed = 1;

// 多帧颜色滞回的目标关联阈值（外接框 IoU；与上游白板判据同量级）
constexpr double kSzuColorMatchIou = 0.3;

// 9 类语义 = 机器人编号，恒等映射**已核实**（2026-09-10）：
//   把板端 dump 的输入帧还原成图后，板显 "1" ↔ argmax=1、板显 "3" ↔ argmax=3；
//   配合 num_id 约定 0=sentry / 1..5=one..five / 6=outpost / 7=base / 8=not_armor
//   （Armor 构造函数桥接 ArmorName 枚举，见 armor.cpp），故本表为恒等，无需修正。
constexpr int kSzuClsMap[kSzuClsNum] = {0, 1, 2, 3, 4, 5, 6, 7, 8};

// Keep only boxes with a usable even-aligned source image intersection.
inline bool szuBoxUsable(const cv::Rect & box, int src_w, int src_h)
{
  cv::Rect roi = box & cv::Rect(0, 0, src_w, src_h);
  roi.x -= roi.x % 2;
  roi.y -= roi.y % 2;
  roi.width -= roi.width % 2;
  roi.height -= roi.height % 2;
  return roi.width >= 8 && roi.height >= 8;
}

void validateModel(const HbDnnModel & model)
{
  if (model.inputW() != 640 || model.inputH() != 480 || model.outputCount() != 3)
    throw std::runtime_error("BpuDetector: expected SZU2026 640x480 NV12 model with 3 outputs");
  const int channels[] = {kSzuColorNum, kSzuClsNum, 2 * kSzuKptNum};
  for (int i = 0; i < 3; ++i) {
    const auto & p = model.outputs(0)[i].properties;
    const auto & d = p.validShape.dimensionSize;
    if (d[0] != 1 || d[1] != channels[i] || d[2] != kSzuAnchors ||
        p.tensorType != HB_DNN_TENSOR_TYPE_F32)
      throw std::runtime_error("BpuDetector: SZU2026 output shape/type mismatch at " + std::to_string(i));
  }
}

}  // namespace

BpuDetector::BpuDetector(const std::string & config_path, bool debug, const std::string & model)
: debug_(debug), corner_refiner_(config_path)
{
  auto yaml = tools::load(config_path);
  score_threshold_ = tools::read<double>(yaml, "score_threshold");
  nms_threshold_ = tools::read<double>(yaml, "nms_threshold");
  min_confidence_ = tools::read<double>(yaml, "min_confidence");
  use_traditional_ = yaml["use_traditional"] ? yaml["use_traditional"].as<bool>() : false;
  // 零拷贝亮度 ROI（P1 改动 A）：SP_RDK_CORNER_LUMA=0 可回退到旧的彩色转换路径，
  // 供同机 A/B 与赛场兜底（见 docs/pitfalls/runtime_constraints.md）。
  corner_luma_ = [] {
    const char * env = std::getenv("SP_RDK_CORNER_LUMA");
    return env == nullptr || std::string(env) != "0";
  }();
  std::printf(
    "[BpuDetector] corner ROI source: %s\n",
    corner_luma_ ? "luma Y-plane (zero-copy)" : "NV12->BGR->GRAY (legacy)");
  std::printf(
    "[BpuDetector] traditional corner refinement %s\n",
    use_traditional_ ? "ENABLED" : "DISABLED");

  // ---- 颜色判定（SZU2026）----
  // 全部键缺省 = 关闭 = 与改前行为逐位一致（历史配置不受影响）；
  // 现役板端 yaml 显式开启，见 docs/reference/camera_and_model.md。
  color_aggregate_ = yaml["color_aggregate"] ? yaml["color_aggregate"].as<bool>() : false;
  color_min_score_ = yaml["color_min_score"] ? yaml["color_min_score"].as<double>() : 0.0;
  color_min_margin_ = yaml["color_min_margin"] ? yaml["color_min_margin"].as<double>() : 0.0;
  color_binary_fallback_ =
    yaml["color_binary_fallback"] ? yaml["color_binary_fallback"].as<bool>() : false;
  color_vote_frames_ = yaml["color_vote_frames"] ? yaml["color_vote_frames"].as<int>() : 0;
  if (yaml["color_gate_action"]) {
    const auto action = yaml["color_gate_action"].as<std::string>();
    if (action == "drop") {
      color_gate_drop_ = true;
    } else if (action != "keep") {
      throw std::runtime_error(
        "BpuDetector: color_gate_action must be \"drop\" or \"keep\", got " + action);
    }
  }

  // ---- ④ 传统视觉判色（独立于模型颜色头）----
  // 缺省 false = 与改前行为逐位一致。参数逐键覆盖 armor_color_cv.hpp 的 struct 默认值，
  // 故 yaml 只需写关心的那几个键。语义与取值依据见 docs/reference/camera_and_model.md。
  color_cv_enable_ = yaml["color_cv_enable"] ? yaml["color_cv_enable"].as<bool>() : false;
  if (yaml["color_cv_strip_frac"])
    color_cv_params_.strip_frac = yaml["color_cv_strip_frac"].as<double>();
  if (yaml["color_cv_inset_frac"])
    color_cv_params_.inset_frac = yaml["color_cv_inset_frac"].as<double>();
  if (yaml["color_cv_max_value"]) color_cv_params_.max_value = yaml["color_cv_max_value"].as<int>();
  if (yaml["color_cv_min_sat"]) color_cv_params_.min_sat = yaml["color_cv_min_sat"].as<int>();
  if (yaml["color_cv_min_box_h"]) color_cv_params_.min_box_h = yaml["color_cv_min_box_h"].as<int>();
  if (yaml["color_cv_min_valid_px"])
    color_cv_params_.min_valid_px = yaml["color_cv_min_valid_px"].as<int>();
  if (yaml["color_cv_min_valid_frac"])
    color_cv_params_.min_valid_frac = yaml["color_cv_min_valid_frac"].as<double>();
  if (yaml["color_cv_min_vote_margin"])
    color_cv_params_.min_vote_margin = yaml["color_cv_min_vote_margin"].as<double>();
  if (color_cv_enable_) {
    std::printf(
      "[BpuDetector] color_cv ENABLED: strip_frac=%.2f inset=%.2f max_v=%d min_s=%d "
      "min_box_h=%d min_valid_px=%d min_valid_frac=%.2f min_vote_margin=%.2f\n",
      color_cv_params_.strip_frac, color_cv_params_.inset_frac, color_cv_params_.max_value,
      color_cv_params_.min_sat, color_cv_params_.min_box_h, color_cv_params_.min_valid_px,
      color_cv_params_.min_valid_frac, color_cv_params_.min_vote_margin);
  }

  const auto model_path = model.empty() ? tools::read<std::string>(yaml, "model_path") : model;
  model_ = std::make_unique<HbDnnModel>(model_path);
  if (model_->inputW() % 2 != 0 || model_->inputH() % 4 != 0) {
    throw std::runtime_error("BpuDetector: model input must be even for NV12 (2x2 subsampling)");
  }
  // 按输出张量一次性判定解码路径（形状不匹配直接抛异常，避免误入另一条路径读越界）
  validateModel(*model_);
  staging_.resize(static_cast<size_t>(model_->inputW()) * model_->inputH() * 3 / 2);
}

CollectStatus BpuDetector::harvest()
{
  if (!in_flight_) return CollectStatus::EMPTY;

  int completed_slot = -1;
  const auto t_wait0 = std::chrono::steady_clock::now();
  const HbStatus st = model_->wait(100, completed_slot);
  const double wait_ms =
    std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t_wait0).count();
  if (st == HbStatus::OK) {
    pending_.valid = true;
    pending_.frame_id = last_submitted_.frame_id;
    pending_.slot = completed_slot;
    pending_.timestamp = last_submitted_.timestamp;
    pending_.attitude = last_submitted_.attitude;
    pending_.img_view = last_submitted_.img_view;
    pending_.src_w = last_submitted_.src_w;
    pending_.src_h = last_submitted_.src_h;
    pending_.raw_view = last_submitted_.raw_view;
    pending_.bayer_layout = last_submitted_.bayer_layout;
    pending_.timings = last_submitted_.timings;
    pending_.timings.wait_ms = wait_ms;
    pending_.failed = false;
    in_flight_ = false;
    return CollectStatus::OK;
  }

  // 已接受的帧必须产生一次 FAILED 结果（不得静默消失）
  pending_.valid = true;
  pending_.frame_id = last_submitted_.frame_id;
  pending_.timestamp = last_submitted_.timestamp;
  pending_.attitude = last_submitted_.attitude;
  pending_.img_view = last_submitted_.img_view;
  pending_.src_w = last_submitted_.src_w;
  pending_.src_h = last_submitted_.src_h;
  pending_.raw_view = last_submitted_.raw_view;
  pending_.bayer_layout = last_submitted_.bayer_layout;
  pending_.timings = last_submitted_.timings;
  pending_.timings.wait_ms = wait_ms;
  pending_.failed = true;
  // The runtime owns any unreleased task. Deliver this source frame exactly once.
  in_flight_ = false;
  return (st == HbStatus::FAULTED) ? CollectStatus::FAULTED : CollectStatus::FRAME_FAILED;
}

CollectStatus BpuDetector::collect() { return harvest(); }

SubmitStatus BpuDetector::submit(
  const cv::Mat & nv12, int frame_id, const Attitude & attitude,
  const std::chrono::steady_clock::time_point & ts)
{
  // 1) 状态检查：上一帧结果未收割 → BUSY（保持流水状态）
  if (pending_.valid) return SubmitStatus::BUSY;
  if (model_ == nullptr) return SubmitStatus::FAULTED;

  if (nv12.empty() || nv12.type() != CV_8UC1 || !nv12.isContinuous() ||
      nv12.rows % 3 != 0 || nv12.cols % 2 != 0) return SubmitStatus::INVALID_INPUT;
  const int src_w = nv12.cols, src_h = nv12.rows * 2 / 3;
  const int dst_w = model_->inputW(), dst_h = model_->inputH();
  if (src_w < 2 || src_h < 2 || src_h % 2 != 0 || frame_id <= last_frame_id_)
    return SubmitStatus::INVALID_INPUT;
  // Geometry must not change while the prior frame is in flight: its decode uses this map.
  if (stream_width_ && (stream_width_ != src_w || stream_height_ != src_h))
    return SubmitStatus::INVALID_INPUT;
  stream_width_ = src_w;
  stream_height_ = src_h;
  const auto t_preprocess0 = std::chrono::steady_clock::now();
  if (src_w == dst_w && src_h == dst_h) {
    lb_scale_ = 1.0;
    lb_pad_x_ = lb_pad_y_ = 0;
    std::memcpy(staging_.data(), nv12.data, staging_.size());
  } else {
    const double scale =
      std::min(static_cast<double>(dst_h) / src_h, static_cast<double>(dst_w) / src_w);
    int new_w = static_cast<int>(std::lround(src_w * scale));
    int new_h = static_cast<int>(std::lround(src_h * scale));
    new_w = std::min(new_w, dst_w) & ~1;  // NV12 内容区尺寸须为偶数
    new_h = std::min(new_h, dst_h) & ~1;
    if (new_w < 2 || new_h < 2) return SubmitStatus::INVALID_INPUT;
    lb_scale_ = scale;
    lb_pad_x_ = ((dst_w - new_w) / 2) & ~1;
    lb_pad_y_ = ((dst_h - new_h) / 2) & ~1;

    uint8_t * y_plane = staging_.data();
    uint8_t * uv_plane = y_plane + static_cast<size_t>(dst_w) * dst_h;
    {
      std::fill(y_plane, y_plane + static_cast<size_t>(dst_w) * dst_h, static_cast<uint8_t>(124));
      std::fill(
        uv_plane, uv_plane + static_cast<size_t>(dst_w) * dst_h / 2, static_cast<uint8_t>(128));
    }

    const int suv_w = src_w / 2, suv_h = src_h / 2;
    // 两种重采样后端（几何等价、逐像素 ≤±1 LSB，对拍见 tests/nv12_resize_test.cpp）：
    //   cv::resize(INTER_LINEAR)：历史行为。⚠ 它本身是多线程的——standard_rdk 的全局
    //     cv::setNumThreads(1) 是为 tiny_resnet/ROI 这类小张量加的，却把这条大张量 resize
    //     也压成单线程：板端实测 4.45 ms（默认线程）vs 8.35 ms（单线程）。线程数现由
    //     SP_RDK_CV_THREADS 控制，默认 4（A/B 拐点：lb 8.84→4.56 ms，age 30.5→21.8 ms）。
    //   自写 NEON 定点（SP_RDK_RESIZE=neon）：单线程即跑赢单线程 OpenCV（板端 6.9 vs 8.35 ms），
    //     且与标量参考逐字节等价；UV(cn=2) 暂走标量。几何恒定 → 系数表只建一次。
    if (resize_neon_) {
      if (!lb_tables_y_ || lb_tables_y_->src_w() != src_w || lb_tables_y_->out_w() != new_w)
        lb_tables_y_ = std::make_unique<ResizeTables>(src_w, src_h, new_w, new_h, 1);
      if (!lb_tables_uv_ || lb_tables_uv_->src_w() != suv_w || lb_tables_uv_->out_w() != new_w / 2)
        lb_tables_uv_ = std::make_unique<ResizeTables>(suv_w, suv_h, new_w / 2, new_h / 2, 2);
      ResizePlane py;
      py.src = nv12.data;
      py.src_w = src_w;
      py.src_h = src_h;
      py.src_stride = src_w;
      py.cn = 1;
      py.dst = y_plane;
      py.dst_stride = dst_w;
      py.off_x = lb_pad_x_;
      py.off_y = lb_pad_y_;
      py.out_w = new_w;
      py.out_h = new_h;
      ResizePlane puv;
      puv.src = nv12.data + static_cast<size_t>(src_w) * src_h;
      puv.src_w = suv_w;
      puv.src_h = suv_h;
      puv.src_stride = src_w;
      puv.cn = 2;
      puv.dst = uv_plane;
      puv.dst_stride = dst_w;
      puv.off_x = lb_pad_x_ / 2;
      puv.off_y = lb_pad_y_ / 2;
      puv.out_w = new_w / 2;
      puv.out_h = new_h / 2;
      resize_bilinear(py, *lb_tables_y_);
      resize_bilinear(puv, *lb_tables_uv_);
    } else {
      // 仅在这条大张量 resize 期间临时放开线程数：OpenCV 线程池的唤醒开销对紧随其后的小
      // ROI 操作（角点修正等）是灾难（实测 0.5 → 14.4 ms），所以全局仍保持单线程。
      struct ThreadScope
      {
        int saved;
        explicit ThreadScope(int n) : saved(cv::getNumThreads())
        {
          if (n != saved) cv::setNumThreads(n);
        }
        ~ThreadScope() { cv::setNumThreads(saved); }
      } scope(resize_threads_);

      cv::Mat src_y(src_h, src_w, CV_8UC1, const_cast<uint8_t *>(nv12.data));
      cv::Mat dst_y(dst_h, dst_w, CV_8UC1, y_plane);
      cv::resize(
        src_y, dst_y(cv::Rect(lb_pad_x_, lb_pad_y_, new_w, new_h)), cv::Size(new_w, new_h), 0, 0,
        cv::INTER_LINEAR);

      cv::Mat src_uv(suv_h, suv_w, CV_8UC2, const_cast<uint8_t *>(nv12.data + src_w * src_h));
      cv::Mat dst_uv(dst_h / 2, dst_w / 2, CV_8UC2, uv_plane);
      cv::resize(
        src_uv, dst_uv(cv::Rect(lb_pad_x_ / 2, lb_pad_y_ / 2, new_w / 2, new_h / 2)),
        cv::Size(new_w / 2, new_h / 2), 0, 0, cv::INTER_LINEAR);
    }

  }
  lb_ms_ = std::chrono::duration<double, std::milli>(
             std::chrono::steady_clock::now() - t_preprocess0)
             .count();

  // 4) 收割上一帧：wait → ReleaseTask 校验 → INVALIDATE（失败时该帧以 FAILED 结果补偿）
  const CollectStatus cs = harvest();
  if (cs == CollectStatus::FAULTED) return SubmitStatus::FAULTED;
  if (cs == CollectStatus::FRAME_FAILED) return SubmitStatus::SUBMIT_FAILED;

  // 5) staging 拷入输入 ION → CLEAN → 提交（输出组由 HbDnnModel 内部交替）
  const auto t_handoff0 = std::chrono::steady_clock::now();
  const HbStatus st = model_->submit(staging_.data());
  last_handoff_ms_ =
    std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t_handoff0)
      .count();
  switch (st) {
    case HbStatus::OK:
      in_flight_ = true;
      last_submitted_.valid = false;
      last_submitted_.frame_id = frame_id;
      last_submitted_.slot = -1;
      last_submitted_.timestamp = ts;
      last_submitted_.attitude = attitude;
      last_submitted_.img_view = nv12;  // Mat 头浅拷贝，数据归调用方槽位
      last_submitted_.src_w = src_w;
      last_submitted_.src_h = src_h;
      last_submitted_.raw_view.release();
      last_submitted_.bayer_layout = 1;
      last_submitted_.failed = false;
      last_submitted_.timings = BpuStageTimings{};
      last_submitted_.timings.letterbox_ms = lb_ms_;
      last_submitted_.timings.submit_ms = last_handoff_ms_;
      last_frame_id_ = frame_id;
      return SubmitStatus::ACCEPTED;
    case HbStatus::BUSY:
      return SubmitStatus::BUSY;
    case HbStatus::FAULTED:
      return SubmitStatus::FAULTED;
    default:
      return SubmitStatus::SUBMIT_FAILED;  // SUBMIT_FAILED / INVALID：已完成帧不受影响
  }
}

SubmitStatus BpuDetector::submitRaw(
  const cv::Mat & raw, int bayer_layout, int frame_id, const Attitude & attitude,
  const std::chrono::steady_clock::time_point & ts)
{
  const auto started = std::chrono::steady_clock::now();
  cv::Mat half_nv12 = bayerToNv12Half(raw, bayer_layout);
  const double downsample_ms = std::chrono::duration<double, std::milli>(
                                 std::chrono::steady_clock::now() - started)
                                 .count();
  if (half_nv12.empty()) return SubmitStatus::INVALID_INPUT;
  const SubmitStatus status = submit(half_nv12, frame_id, attitude, ts);
  if (status == SubmitStatus::ACCEPTED) {
    last_submitted_.raw_view = raw;
    last_submitted_.bayer_layout = bayer_layout;
    last_submitted_.timings.raw_downsample_ms = downsample_ms;
  }
  return status;
}

DetectResult BpuDetector::fetch()
{
  DetectResult r;
  if (!pending_.valid) {
    r.state = DetectResult::NOT_READY;
    return r;
  }
  if (pending_.failed) {
    r.state = DetectResult::FAILED;
    r.frame_id = pending_.frame_id;
    r.timestamp = pending_.timestamp;
    r.attitude = pending_.attitude;
    r.raw_view = pending_.raw_view;
    r.bayer_layout = pending_.bayer_layout;
    r.timings = pending_.timings;
  } else {
    auto armors = decodeSzu2026From(pending_.slot, pending_.img_view);
    r.state = DetectResult::OK;
    r.frame_id = pending_.frame_id;
    r.timestamp = pending_.timestamp;
    r.attitude = pending_.attitude;
    r.raw_view = pending_.raw_view;
    r.bayer_layout = pending_.bayer_layout;
    r.armors = std::move(armors);
    r.timings = pending_.timings;
    r.timings.decode_ms = decode_ms_;
    restoreRawGeometry(r, pending_);
    refineCorners(r, pending_);
  }
  last_frame_diagnostics_ = {r.frame_id, r.corner_refine, r.timings};
  pending_ = PendingFrame{};
  return r;
}

DetectResult BpuDetector::drain()
{
  // 先 pending，再在飞帧；全部排空后 NOT_READY
  if (pending_.valid) return fetch();
  if (in_flight_) {
    int completed_slot = -1;
    const auto t_wait0 = std::chrono::steady_clock::now();
    const HbStatus st = model_->wait(100, completed_slot);
    const double wait_ms = std::chrono::duration<double, std::milli>(
                             std::chrono::steady_clock::now() - t_wait0)
                             .count();
    DetectResult r;
    r.frame_id = last_submitted_.frame_id;
    r.timestamp = last_submitted_.timestamp;
    r.attitude = last_submitted_.attitude;
    r.raw_view = last_submitted_.raw_view;
    r.bayer_layout = last_submitted_.bayer_layout;
    r.timings = last_submitted_.timings;
    r.timings.wait_ms = wait_ms;
    if (st == HbStatus::OK) {
      r.state = DetectResult::OK;
      r.armors = decodeSzu2026From(completed_slot, last_submitted_.img_view);
      r.timings.decode_ms = decode_ms_;
      restoreRawGeometry(r, last_submitted_);
      refineCorners(r, last_submitted_);
    } else {
      r.state = DetectResult::FAILED;
    }
    in_flight_ = false;
    last_frame_diagnostics_ = {r.frame_id, r.corner_refine, r.timings};
    return r;
  }
  DetectResult r;
  r.state = DetectResult::NOT_READY;
  return r;
}

std::list<Armor> BpuDetector::detect(const cv::Mat & img, int frame_count)
{
  // 同步组合（约定流水为空时使用）：丢弃旧结果 → submit 本帧 → drain 收本帧
  if (pending_.valid) (void)fetch();  // 旧结果在同步模式下直接消费掉
  if (in_flight_) {
    int slot = -1;
    (void)model_->wait(100, slot);
    in_flight_ = false;
  }
  const auto st = submit(img, frame_count, Attitude{}, std::chrono::steady_clock::now());
  if (st != SubmitStatus::ACCEPTED) {
    if (debug_) std::printf("[bpu] submit failed: %d\n", static_cast<int>(st));
    return {};
  }
  auto result = drain();  // 收本帧（pending 空 → 直接 wait 在飞的本帧）
  if (debug_) {
    std::printf("[bpu] sync detect: %zu armors\n", result.armors.size());
  }
  return (result.state == DetectResult::OK) ? std::move(result.armors) : std::list<Armor>{};
}

std::list<Armor> BpuDetector::decodeSzu2026From(int slot, const cv::Mat & nv12)
{
  // src_w/src_h 用于 szuBoxUsable 的等价无效框判据；nv12 还供第 ④ 级传统视觉判色使用
  const int src_w = nv12.cols;
  const int src_h = nv12.rows / 3 * 2;
  const auto t_dec0 = std::chrono::steady_clock::now();
  const auto & outs = model_->outputs(slot);
  const auto * color = static_cast<const float *>(outs[0].sysMem[0].virAddr);
  const auto * armor = static_cast<const float *>(outs[1].sysMem[0].virAddr);
  const auto * kpt = static_cast<const float *>(outs[2].sysMem[0].virAddr);

  // 第一遍：conf = max(armor[0..8])（V8-21 无独立 objectness），按阈值收集候选
  const float conf_th = static_cast<float>(std::max(0.0, std::min(score_threshold_, 0.999)));
  struct Cand
  {
    int idx;
    float conf;
  };
  std::vector<Cand> cands;
  cands.reserve(64);
  float conf_max = 0.0f;
  for (int i = 0; i < kSzuAnchors; ++i) {
    float c = armor[i];
    for (int ch = 1; ch < kSzuClsNum; ++ch)
      c = std::max(c, armor[static_cast<size_t>(ch) * kSzuAnchors + i]);
    if (c > conf_max) conf_max = c;
    if (c >= conf_th) cands.push_back({i, c});
  }
  constexpr size_t kMaxCandidates = 300;
  if (cands.size() > kMaxCandidates) {
    std::nth_element(
      cands.begin(), cands.begin() + kMaxCandidates, cands.end(),
      [](const Cand & a, const Cand & b) { return a.conf > b.conf; });
    cands.resize(kMaxCandidates);
  }

  // 第二遍：角点还原 + 颜色/类别 argmax（颜色只按候选记录，定色统一放到 NMS 之后）
  //
  // Det 聚合了该候选 anchor 的全部证据：外接框、检测置信度、4 个颜色通道原始得分
  // （sigmoid 后概率）、类别 argmax。颜色**不在这里定**——裸 argmax 只看单个 anchor，
  // 而同一装甲板在 stride 8/16/32 上都有候选，晃动时被 NMS 保留的那个会换，颜色随之翻转。
  struct Det
  {
    cv::Rect box;
    float score = 0.f;
    cv::Point2f kps[kSzuKptNum];            // POD：避免逐候选堆分配（候选上限 300）
    float ch[kSzuColorNum] = {0, 0, 0, 0};  // 本 anchor 的 4 通道得分
    int anchor_best = 0;                    // 本 anchor 裸 argmax 通道
    int num_arg = 0;                        // 映射后的 num_id（Armor 构造 #4 语义）
    int raw_cls = 0;
  };
  std::vector<Det> dets;
  dets.reserve(cands.size());
  std::vector<int> nms_sel;  // NMS 输入 → dets 下标；集合与顺序均与改前一致（见下）
  int n_color_skipped = 0;
  int n_box_skipped = 0;  // 无效框（与画面求交并偶对齐后 <8×8）：复核关闭后在此显式丢弃
  for (const auto & cand : cands) {
    const int i = cand.idx;
    // kpt 已是网络输入图绝对坐标（图内含 stride 缩放 + 栅格偏移），无需再做 grid 还原
    cv::Point2f raw[kSzuKptNum];
    for (int j = 0; j < kSzuKptNum; ++j) {
      raw[j] = cv::Point2f(
        kpt[static_cast<size_t>(2 * j) * kSzuAnchors + i],
        kpt[static_cast<size_t>(2 * j + 1) * kSzuAnchors + i]);
    }
    if (!std::all_of(std::begin(raw), std::end(raw), [](const auto & p) {
          return std::isfinite(p.x) && std::isfinite(p.y) && std::abs(p.x) < 1e6F && std::abs(p.y) < 1e6F;
        })) continue;
    Det det;
    for (int j = 0; j < kSzuKptNum; ++j) {
      const cv::Point2f & p = raw[kSzuKptPerm[j]];
      det.kps[j] = cv::Point2f(
        static_cast<float>((p.x - lb_pad_x_) / lb_scale_),
        static_cast<float>((p.y - lb_pad_y_) / lb_scale_));
    }
    det.box = cv::boundingRect(std::vector<cv::Point2f>(det.kps, det.kps + kSzuKptNum));
    if (det.box.width <= 0 || det.box.height <= 0) continue;

    // 颜色通道（4 通道，每通道步长 kSzuAnchors）
    for (int ch = 0; ch < kSzuColorNum; ++ch)
      det.ch[ch] = color[static_cast<size_t>(ch) * kSzuAnchors + i];
    for (int ch = 1; ch < kSzuColorNum; ++ch)
      if (det.ch[ch] > det.ch[det.anchor_best]) det.anchor_best = ch;

    int abest = 0;
    for (int ch = 1; ch < kSzuClsNum; ++ch)
      if (
        armor[static_cast<size_t>(ch) * kSzuAnchors + i] >
        armor[static_cast<size_t>(abest) * kSzuAnchors + i])
        abest = ch;
    det.raw_cls = abest;
    det.num_arg = kSzuClsMap[abest];
    det.score = cand.conf;

    // 白/紫：无状态解码无法复现上游的时序白板判据 → 不进 NMS（与改前逐位等价，
    // 且**不得**为了让它们参与颜色聚合而塞进 NMS 输入，否则 NMS 结果集会变）
    if (kSzuColorMap[det.anchor_best] < 0) {
      ++n_color_skipped;
    } else {
      nms_sel.push_back(static_cast<int>(dets.size()));
    }
    dets.push_back(det);
  }

  // NMS 输入 = 有效框且颜色 argmax 非白/紫的候选，顺序仍按 anchor 递进 → 与改前完全一致
  std::vector<cv::Rect> boxes;
  std::vector<float> scores;
  boxes.reserve(nms_sel.size());
  scores.reserve(nms_sel.size());
  for (int d : nms_sel) {
    boxes.push_back(dets[d].box);
    scores.push_back(dets[d].score);
  }

  std::vector<int> keep;
  if (!boxes.empty()) {
    nmsBoxes(
      boxes, scores, static_cast<float>(score_threshold_), static_cast<float>(nms_threshold_),
      keep);
  }

  // ③ 多帧颜色滞回：进入本帧前把上一帧记忆标记为未占用，并清空重建缓冲
  if (color_vote_frames_ > 1) {
    for (auto & m : color_mem_) m.matched = false;
    color_mem_next_.clear();
  } else if (!color_mem_.empty()) {
    color_mem_.clear();
  }

  std::list<Armor> armors;
  color_probes_.clear();
  int n_color_gated = 0;        // ② 被置信度/margin 门限判为不可信
  int n_color_voted = 0;        // ③ 被多帧滞回改写过颜色
  int n_color_cv_decided = 0;   // ④ 传统判色给出有效结论（跳过 ② 门限）
  int n_color_cv_override = 0;  // ④ 其中与模型颜色冲突、由 CV 覆盖的条数
  double cv_ms_total = 0.0;     // ④ 传统判色累计耗时（诊断：与 lb/dec 同级）
  for (int k : keep) {
    const Det & det = dets[nms_sel[k]];
    if (det.score < min_confidence_) continue;
    // 等价无效框判据：过滤与源图求交后不足8×8的无效框。
    // 放在 NMS **之后**，以保证 NMS 输入集合与改前完全一致（放在候选循环里会改变 NMS 结果）。
    if (!szuBoxUsable(det.box, src_w, src_h)) {
      ++n_box_skipped;
      continue;
    }
    if (det.num_arg == static_cast<int>(ArmorName::not_armor)) continue;

    // ---- ① 框内多 anchor 颜色聚合 ----
    // 把落在保留框内的**全部**候选 anchor（含自身 argmax 为白/紫的）按 conf 加权平均后定色。
    // 裸 argmax 只用 NMS 保留的那一个 anchor，而同一装甲板在 stride 8/16/32 上都有候选，
    // 晃动（运动模糊）时被保留的 anchor 会在它们之间跳变，颜色随之在蓝/红间翻转 —— 聚合
    // 把整块装甲板的证据合起来投票，单帧即可稳住。
    float ch_agg[kSzuColorNum] = {0, 0, 0, 0};  // conf 加权均值：用于**定色**（投票）
    float ch_max[kSzuColorNum] = {0, 0, 0, 0};  // 逐通道 max：用于**门限**（最强证据）
    int n_anchor = 1;
    int anchor_votes[kSzuColorNum] = {0, 0, 0, 0};
    if (color_aggregate_) {
      float weight_sum = 0.f;
      n_anchor = 0;
      for (const auto & other : dets) {
        const cv::Point c(other.box.x + other.box.width / 2, other.box.y + other.box.height / 2);
        if (!det.box.contains(c)) continue;
        const float w = std::max(other.score, 1e-3f);  // conf 加权；下限防 0 权重
        for (int ch = 0; ch < kSzuColorNum; ++ch) {
          ch_agg[ch] += w * other.ch[ch];
          ch_max[ch] = std::max(ch_max[ch], other.ch[ch]);
        }
        weight_sum += w;
        ++anchor_votes[other.anchor_best];
        ++n_anchor;
      }
      if (weight_sum > 0) {
        for (int ch = 0; ch < kSzuColorNum; ++ch) ch_agg[ch] /= weight_sum;
      } else {  // 理论不可达（自身必在框内）；兜底退回本 anchor
        for (int ch = 0; ch < kSzuColorNum; ++ch) {
          ch_agg[ch] = det.ch[ch];
          ch_max[ch] = det.ch[ch];
        }
        n_anchor = 1;
        anchor_votes[det.anchor_best] = 1;
      }
    } else {
      for (int ch = 0; ch < kSzuColorNum; ++ch) {
        ch_agg[ch] = det.ch[ch];
        ch_max[ch] = det.ch[ch];
      }
      anchor_votes[det.anchor_best] = 1;
    }

    // 定色：聚合（或单 anchor）均值 argmax。均值能压住个别 anchor 的跳变，是"多数表决"。
    int cb = 0;
    for (int ch = 1; ch < kSzuColorNum; ++ch)
      if (ch_agg[ch] > ch_agg[cb]) cb = ch;
    // 门限：用**逐通道 max**（最强 anchor 的证据）而非均值 —— 均值会被框内弱 anchor 稀释，
    // 否则一个清晰的红板也会因稀释而低于门限被误丢（实测已复现该误伤）。
    float second_max = 0.f;
    for (int ch = 0; ch < kSzuColorNum; ++ch)
      if (ch != cb && ch_max[ch] > second_max) second_max = ch_max[ch];
    float color_score = ch_max[cb];
    float color_margin = color_score - second_max;
    const int n_disagree = n_anchor - anchor_votes[cb];  // 与聚合结果不一致的 anchor 数

    // ---- ④ 传统视觉判色（独立于模型颜色头）----
    // 【位置关键】必须插在"白/紫丢弃"**之前**：模型把蓝板误判成白/紫时，旧逻辑会在此
    // 直接 continue，CV 就再无救回机会。CV 判 UNKNOWN 时下面走的分支与改前逐位一致。
    const int model_cid = kSzuColorMap[cb];
    CvColorVote cv;
    if (color_cv_enable_) {
      const auto t_cv0 = std::chrono::steady_clock::now();
      cv = voteArmorColorNv12(nv12, det.kps, color_cv_params_);
      cv_ms_total += std::chrono::duration<double, std::milli>(
                       std::chrono::steady_clock::now() - t_cv0)
                       .count();
    }
    // 取证状态（0=CV 关闭 / 1=CV UNKNOWN→用模型 / 2=一致 / 3=CV 覆盖模型 / 4=白紫被 CV 救回）
    int cv_state = 0;
    if (color_cv_enable_) {
      if (!cv.valid) {
        cv_state = 1;
      } else if (model_cid < 0) {
        cv_state = 4;
      } else if (model_cid == cv.color) {
        cv_state = 2;
      } else {
        cv_state = 3;
      }
    }

    // CV 有效 = 独立确证：直接采用并**跳过 ② 门限**（门限是模型置信度语义，对 CV 无意义）
    const bool cv_decided = cv.valid;
    int cid = cv_decided ? cv.color : model_cid;
    if (cid < 0) {
      // 模型判白/紫，且 CV 未能救回。默认沿用改前行为丢弃；开启 color_binary_fallback 时，
      // 若蓝/红仍有分量则退回二者中较大者（上游对白板还要 5 帧同色判据，本路径退化为
      // "单帧多数"）。注意 color_skip 的计数口径：此处只统计 NMS 保留框内的白/紫，
      // 改前统计的是候选级，故该 debug 计数与旧日志不可直接比较（其余计数口径均与改前一致）。
      if (!color_binary_fallback_ || std::max(ch_agg[kSzuChBlue], ch_agg[kSzuChRed]) <= 0.f) {
        ++n_color_skipped;
        continue;
      }
      cb = ch_agg[kSzuChBlue] >= ch_agg[kSzuChRed] ? kSzuChBlue : kSzuChRed;
      cid = kSzuColorMap[cb];
      color_score = ch_max[cb];
      color_margin = std::fabs(ch_max[kSzuChBlue] - ch_max[kSzuChRed]);
    }

    // ---- ② 置信度 / margin 门限 ----
    // 门限只否决"新目标"的定色：已有关联颜色历史的目标宁可沿用历史色（交由 ③ 决定），
    // 否则低置信单帧会让真敌人（红板）直接消失 —— 漏检比误判更难补救。
    // CV 已独立确证时整段跳过（不再计入 gated 计数）。
    const bool gated = !cv_decided && ((color_min_score_ > 0 && color_score < color_min_score_) ||
                                       (color_min_margin_ > 0 && color_margin < color_min_margin_));
    const bool dropped = gated && color_gate_drop_ && !hasColorHistory(det.box);
    if (gated) ++n_color_gated;
    if (cv_decided) ++n_color_cv_decided;
    if (cv_decided && model_cid >= 0 && model_cid != cv.color) ++n_color_cv_override;

    // ---- ③ 目标级多帧滞回 ----
    int final_cid = cid;
    bool voted = false;
    if (!dropped && color_vote_frames_ > 1) {
      final_cid = stabilizeColorByHistory(det.box, cid);
      voted = (final_cid != cid);
      if (voted) ++n_color_voted;
    }

    // 颜色映射 0=blue / 1=red 由 Armor 构造 #4 统一承担（见 armor.cpp）
    Armor armor(
      final_cid, det.num_arg, det.score, det.box,
      std::vector<cv::Point2f>(det.kps, det.kps + kSzuKptNum));
    if (armor.name == ArmorName::base) armor.type = ArmorType::big;

    if (debug_) {
      ColorProbe p;
      p.box = det.box;
      p.conf = det.score;
      for (int ch = 0; ch < kSzuColorNum; ++ch) p.ch[ch] = ch_agg[ch];
      p.anchor_best = det.anchor_best;
      p.agg_best = cb;
      p.anchors = n_anchor;
      p.disagree = n_disagree;
      p.color = dropped ? -1 : final_cid;
      p.score = color_score;
      p.margin = color_margin;
      p.gated = gated;
      p.voted = voted;
      p.model_color = model_cid;
      p.cv_color = cv.valid ? cv.color : -1;
      p.cv_margin = cv.margin;
      p.cv_pixels = cv.n_valid;
      p.cv_state = cv_state;
      color_probes_.push_back(p);

      std::printf(
        "[bpu][szu2026] %-5s %-8s conf=%.3f box=(%d,%d,%d,%d) raw_cls=%d | ch=[%.3f %.3f %.3f "
        "%.3f] anchor=%d agg=%d n=%d disagree=%d score=%.3f margin=%.3f model=%d cv=%d/%d "
        "cv_px=%d cv_m=%.2f cv_state=%d%s%s%s\n",
        auto_aim::COLORS[armor.color].c_str(), auto_aim::ARMOR_NAMES[armor.name].c_str(),
        armor.confidence, armor.box.x, armor.box.y, armor.box.width, armor.box.height, det.raw_cls,
        ch_agg[0], ch_agg[1], ch_agg[2], ch_agg[3], det.anchor_best, cb, n_anchor, n_disagree,
        color_score, color_margin, model_cid, cv.valid ? 1 : 0, cv.valid ? cv.color : -1,
        cv.n_valid, cv.margin, cv_state, gated ? " GATED" : "", voted ? " VOTED" : "",
        dropped ? " DROPPED" : "");
    }
    if (dropped) continue;
    armors.push_back(std::move(armor));
  }

  // ③ 记忆滚动：本帧重建结果成为下一帧的参照（未被匹配到的历史项自然老化出队）
  if (color_vote_frames_ > 1) color_mem_ = std::move(color_mem_next_);

  decode_ms_ =
    std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t_dec0).count();
  if (debug_) {
    std::printf(
      "[bpu][szu2026] conf_max=%.3f cands=%zu keep=%zu armors=%zu color_skip=%d box_skip=%d "
      "gated=%d voted=%d color_cfg(agg=%d min_score=%.2f min_margin=%.2f vote=%d fallback=%d "
      "gate_drop=%d) cv_cfg(enable=%d decided=%d override=%d cv=%.3fms) "
      "lb(scale=%.4f,pad_x=%d,pad_y=%d) stage(lb=%.2fms,dec=%.2fms) "
      "(score=%.2f nms=%.2f min_conf=%.2f)\n",
      conf_max, cands.size(), keep.size(), armors.size(), n_color_skipped, n_box_skipped,
      n_color_gated, n_color_voted, color_aggregate_ ? 1 : 0, color_min_score_, color_min_margin_,
      color_vote_frames_, color_binary_fallback_ ? 1 : 0, color_gate_drop_ ? 1 : 0,
      color_cv_enable_ ? 1 : 0, n_color_cv_decided, n_color_cv_override, cv_ms_total, lb_scale_,
      lb_pad_x_, lb_pad_y_, lb_ms_, decode_ms_, score_threshold_, nms_threshold_,
      min_confidence_);
  }
  return armors;
}

bool BpuDetector::hasColorHistory(const cv::Rect & box) const
{
  // 仅在 ③ 开启（color_mem_ 有内容）时可能为真；未开启时等价于"无历史"，门限按配置生效
  for (const ColorMemory & m : color_mem_) {
    const double inter = (m.box & box).area();
    if (inter <= 0) continue;
    const double uni = static_cast<double>(m.box.area()) + box.area() - inter;
    if (uni > 0 && inter / uni >= kSzuColorMatchIou) return true;
  }
  return false;
}

int BpuDetector::stabilizeColorByHistory(const cv::Rect & box, int color)
{
  // 在上一帧记忆里找 IoU 最大且本帧尚未被占用的项（一帧内一个历史项只关联一个目标）
  int best = -1;
  double best_iou = kSzuColorMatchIou;
  for (int i = 0; i < static_cast<int>(color_mem_.size()); ++i) {
    const ColorMemory & m = color_mem_[i];
    if (m.matched) continue;
    const double inter = (m.box & box).area();
    if (inter <= 0) continue;
    const double uni = static_cast<double>(m.box.area()) + box.area() - inter;
    const double iou = uni > 0 ? inter / uni : 0.0;
    if (iou > best_iou) {
      best_iou = iou;
      best = i;
    }
  }

  ColorMemory next;
  next.box = box;
  int out = color;
  if (best < 0) {  // 新目标：直接采信本帧颜色
    next.color = color;
    next.streak = 1;
  } else {
    const ColorMemory & prev = color_mem_[best];
    color_mem_[best].matched = true;
    if (prev.color == color) {
      next.color = color;
      next.streak = prev.streak + 1;
    } else if (prev.other + 1 >= color_vote_frames_) {
      // 连续 color_vote_frames_ 帧都与已确立颜色不同 → 允许换色（真换色/目标切入）
      next.color = color;
      next.streak = 1;
    } else {
      // 滞回：维持已确立颜色，仅累计挑战计数（抑制晃动引起的单帧翻转）
      next.color = prev.color;
      next.streak = prev.streak;
      next.other = prev.other + 1;
      out = prev.color;
    }
  }
  color_mem_next_.push_back(next);
  return out;
}

BpuDetector::CornerRefineStats BpuDetector::cornerRefineStats() const
{
  CornerRefineStats stats;
  stats.attempts = corner_attempts_;
  stats.successes = corner_successes_;
  if (corner_attempts_ != 0)
    stats.average_ms = corner_ms_total_ / static_cast<double>(corner_attempts_);
  if (corner_successes_ != 0)
    stats.mean_shift_px = corner_shift_total_ / static_cast<double>(corner_successes_);
  const double n = static_cast<double>(corner_attempts_);
  if (corner_attempts_ != 0) {
    stats.roi_convert_average_ms = corner_roi_convert_total_ / n;
    stats.roi_area_average = corner_roi_area_total_ / n;
    stats.roi_area_min = corner_roi_area_min_;
    stats.roi_area_max = corner_roi_area_max_;
    stats.threshold_average_ms = corner_threshold_total_ / n;
    stats.contours_average_ms = corner_contours_total_ / n;
    stats.minarea_average_ms = corner_minarea_total_ / n;
  }
  return stats;
}

void BpuDetector::restoreRawGeometry(DetectResult & result, const PendingFrame & frame) const
{
  if (frame.raw_view.empty() || frame.img_view.empty()) return;
  // 解码发生在送入模型的几何域（RAW 支路为 1/2 降采样副本，旧 NV12 支路为原尺寸槽），
  // 因此必须按「实际提交的源尺寸」而非常量 2 还原。用 img_view 的行数推高会把
  // 半分辨率副本的高度先算错一次（1024/3*2=682），得到 1.6 而非 2.0 的 Y 比例。
  if (frame.src_w <= 0 || frame.src_h <= 0) return;
  const float sx = static_cast<float>(frame.raw_view.cols) / frame.src_w;
  const float sy = static_cast<float>(frame.raw_view.rows) / frame.src_h;
  if (!(sx > 0.0F) || !(sy > 0.0F)) return;
  for (auto & armor : result.armors) {
    for (auto & point : armor.points) {
      point.x *= sx;
      point.y *= sy;
    }
    armor.box = cv::boundingRect(armor.points);
  }
}

namespace
{
/// 把四角点顺序规范化为 [左上, 右上, 右下, 左下] —— solver 的 object points 约定
/// （solver.cpp 的 SMALL/BIG_ARMOR_POINTS：armor.points[i] ↔ object_points[i] 直接喂
/// solvePnP，顺序错则姿态全错）。
///
/// 为什么需要这层防线：各 decode 路径的点序置换表（kSzuKptPerm）
/// 都绑定"某个模型版本的原始输出序"；换模型、换 decode 路径或精修回退都可能让最终顺序偏离
/// 约定。一旦偏离，PnP 解出的姿态随之偏移（典型症状：检测框贴合装甲板，但整车模型/重投影框
/// 相对装甲板转 90°——"宽"与"高"方向被互换，且板中心位置基本不变，所以瞄准未必察觉）。
///
/// 这里按图像几何重排，与上游顺序无关且幂等：只要四个角的位置正确（框贴合目标），
/// "上边两点按 x 排序 + 下边两点按 x 排序"就唯一确定约定顺序。与精修成功时的输出
/// （[左灯条上, 右灯条上, 右灯条下, 左灯条下]）在装甲板直立（roll 小）的场景下一致——
/// 这正是 solver 的 15° 安装倾角假设的适用场景。
void normalizeCornerOrder(std::list<Armor> & armors)
{
  for (auto & armor : armors) {
    if (armor.points.size() != 4) continue;
    if (!std::all_of(armor.points.begin(), armor.points.end(), [](const cv::Point2f & p) {
          return std::isfinite(p.x) && std::isfinite(p.y);
        }))
      continue;

    std::array<cv::Point2f, 4> pts{
      armor.points[0], armor.points[1], armor.points[2], armor.points[3]};
    std::sort(pts.begin(), pts.end(), [](const cv::Point2f & a, const cv::Point2f & b) {
      return a.y < b.y;
    });
    const auto by_x = [](const cv::Point2f & a, const cv::Point2f & b) { return a.x < b.x; };
    const auto tl = std::min(pts[0], pts[1], by_x);
    const auto tr = std::max(pts[0], pts[1], by_x);
    const auto bl = std::min(pts[2], pts[3], by_x);
    const auto br = std::max(pts[2], pts[3], by_x);
    armor.points = {tl, tr, br, bl};
  }
}
}  // namespace

void BpuDetector::refineCorners(DetectResult & result, const PendingFrame & frame)
{
  result.corner_refine = CornerRefineFrameStats{};
  result.corner_refine.enabled = use_traditional_;
  if (result.state != DetectResult::OK) return;
  // 点序规范化与精修开关无关：必须在任何下游使用（solver/tracker）之前无条件保证。
  // 精修成功时会按灯条左右/上下自己重排、天然满足约定；失败回退或未启用时靠这里兜底。
  normalizeCornerOrder(result.armors);
  if (!use_traditional_ || frame.img_view.empty()) return;

  const bool raw_path = !frame.raw_view.empty();
  const cv::Size source_size = raw_path
                                 ? frame.raw_view.size()
                                 : cv::Size(frame.img_view.cols, frame.img_view.rows / 3 * 2);
  for (auto & armor : result.armors) {
    const auto started = std::chrono::steady_clock::now();
    ++corner_attempts_;
    ++result.corner_refine.attempts;

    const cv::Rect requested = corner_refiner_.sourceRoi(armor, source_size);
    cv::Rect actual;
    cv::Mat roi_image;
    const auto convert_started = std::chrono::steady_clock::now();
    if (requested.width > 0 && requested.height > 0) {
      if (raw_path) {
        roi_image = bayerRoiToGray(frame.raw_view, requested, frame.bayer_layout, actual);
      } else if (corner_luma_) {
        // 零拷贝亮度 ROI：精修只需要亮度，而 NV12 的 **Y 平面**就是它。
        // 原先走 roi_nv12_to_bgr（2 次 copyTo + NV12→BGR）+ binaryImage（BGR→GRAY）两次彩色
        // 转换，实测占单次尝试 ~80%（142k ROI：取图 3.30 ms vs 零拷贝阈值化 0.08 ms，
        // 见 tests/armor_corner_refiner_test --bench）。偶对齐口径与 roi_nv12_to_bgr 一致。
        const int src_w_full = frame.img_view.cols;
        const int src_h_full = frame.img_view.rows / 3 * 2;
        const cv::Rect r =
          auto_aim::ArmorCornerRefiner::alignedRoi(requested, {src_w_full, src_h_full});
        if (r.width > 0) {
          const cv::Mat luma(
            src_h_full, src_w_full, CV_8UC1, const_cast<uint8_t *>(frame.img_view.data));
          actual = r;
          roi_image = luma(r);
        }
      } else {
        roi_image = roi_nv12_to_bgr(frame.img_view, requested, actual);
      }
    }
    const double convert_ms = std::chrono::duration<double, std::milli>(
                                std::chrono::steady_clock::now() - convert_started)
                                .count();
    result.timings.roi_convert_ms += convert_ms;
    corner_roi_convert_total_ += convert_ms;
    if (requested.width > 0 && requested.height > 0) {
      const uint64_t area = static_cast<uint64_t>(requested.area());
      corner_roi_area_total_ += static_cast<double>(area);
      if (corner_roi_area_min_ == 0 || area < corner_roi_area_min_) corner_roi_area_min_ = area;
      if (area > corner_roi_area_max_) corner_roi_area_max_ = area;
    }

    auto_aim::CornerRefineResult refined;
    if (!roi_image.empty()) {
      const cv::Point2f origin(static_cast<float>(actual.x), static_cast<float>(actual.y));
      // RAW 支路与零拷贝亮度路径都是 CV_8UC1 → 走 refineGray（只做阈值化）
      refined = (raw_path || corner_luma_) ? corner_refiner_.refineGray(armor, roi_image, origin)
                                          : corner_refiner_.refine(armor, roi_image, origin);
    }

    corner_threshold_total_ += refined.threshold_ms;
    corner_contours_total_ += refined.contours_ms;
    corner_minarea_total_ += refined.minarea_ms;
    const double elapsed_ms = std::chrono::duration<double, std::milli>(
                                std::chrono::steady_clock::now() - started)
                                .count();
    corner_ms_total_ += elapsed_ms;
    result.corner_refine.total_ms += elapsed_ms;
    if (refined.success) {
      ++corner_successes_;
      ++result.corner_refine.successes;
      corner_shift_total_ += refined.mean_shift_px;
      result.corner_refine.mean_shift_px += refined.mean_shift_px;
    }
  }
  if (result.corner_refine.successes != 0)
    result.corner_refine.mean_shift_px /= result.corner_refine.successes;
  result.timings.corner_ms = result.corner_refine.total_ms;
}

cv::Mat BpuDetector::roi_nv12_to_bgr(const cv::Mat & nv12, const cv::Rect & box) const
{
  cv::Rect roi;
  return roi_nv12_to_bgr(nv12, box, roi);
}

cv::Mat BpuDetector::roi_nv12_to_bgr(
  const cv::Mat & nv12, const cv::Rect & box, cv::Rect & roi) const
{
  const int src_h = nv12.rows / 3 * 2, src_w = nv12.cols;
  roi = box & cv::Rect(0, 0, src_w, src_h);
  roi.x -= roi.x % 2;
  roi.y -= roi.y % 2;
  roi.width -= roi.width % 2;
  roi.height -= roi.height % 2;
  if (roi.width < 8 || roi.height < 8) return {};

  // Y 平面与 UV 平面分别取 ROI，重组成连续 NV12 后整块转 BGR
  cv::Mat packed(roi.height * 3 / 2, roi.width, CV_8UC1);
  nv12(cv::Rect(roi.x, roi.y, roi.width, roi.height)).copyTo(packed.rowRange(0, roi.height));
  nv12(cv::Rect(roi.x, src_h + roi.y / 2, roi.width, roi.height / 2))
    .copyTo(packed.rowRange(roi.height, roi.height * 3 / 2));
  cv::Mat bgr;
  cv::cvtColor(packed, bgr, cv::COLOR_YUV2BGR_NV12);
  return bgr;
}

}  // namespace bpu
