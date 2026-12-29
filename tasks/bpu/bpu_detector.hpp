#ifndef BPU__BPU_DETECTOR_HPP_
#define BPU__BPU_DETECTOR_HPP_

#include <chrono>
#include <cstdint>
#include <list>
#include <memory>
#include <opencv2/opencv.hpp>
#include <string>
#include <vector>

#include "hb_dnn_runtime.hpp"
#include "nv12_resize.hpp"
#include "tasks/auto_aim/armor_corner_refiner.hpp"
#include "tasks/auto_aim/armor.hpp"
#include "tasks/bpu/armor_color_cv.hpp"

namespace bpu
{

/// 提交状态（与执行结果分离）：未被接受的帧不占用结果槽位
enum class SubmitStatus
{
  ACCEPTED,       // 已接受（最终将产生且仅产生一次 OK/FAILED 结果）
  BUSY,           // 流水满（上一帧结果未 fetch），状态保持
  INVALID_INPUT,  // 几何/尺寸非法
  SUBMIT_FAILED,  // 底层提交被拒（可重试错误，已完成帧不受影响）
  FAULTED         // 底层故障态，需进程级恢复
};

/// 收割状态（collect() 返回）：与 SubmitStatus 区分，避免"未提交"与"未收割"混淆
enum class CollectStatus
{
  EMPTY,         // 无在飞帧（首帧 / 已排空）
  OK,            // 已收割一帧结果存入 pending，可 fetch
  FRAME_FAILED,  // 已收割，但该帧以 FAILED 结果补偿（仍由 fetch 交付一次）
  FAULTED        // 底层故障态，需进程级恢复
};

/// 云台姿态快照（取帧附近采样；结果随帧返回，防世界坐标错帧）
/// 欧拉角单位为度，仅作调试/显示保留；解算统一用 quat_*（顺序 w,x,y,z，机体→世界，
/// 来自姿态源）。
struct Attitude
{
  double yaw = 0, pitch = 0, roll = 0;
  double quat_w = 1, quat_x = 0, quat_y = 0, quat_z = 0;
};

struct CornerRefineFrameStats
{
  bool enabled = false;
  uint32_t attempts = 0;
  uint32_t successes = 0;
  double total_ms = 0.0;
  double mean_shift_px = 0.0;
};

struct BpuStageTimings
{
  double raw_downsample_ms = 0.0;
  double letterbox_ms = 0.0;
  double wait_ms = 0.0;
  double submit_ms = 0.0;
  double decode_ms = 0.0;
  double corner_ms = 0.0;
  double roi_convert_ms = 0.0;
};

/// 检测结果（三态）：FAILED 不得被 tracker 当作漏检
struct DetectResult
{
  enum State
  {
    NOT_READY,  // 流水尚无结果（首帧 / 已排空）
    OK,         // 推理成功（armors 可为空 = 真实零检测）
    FAILED      // 推理或释放失败
  };
  State state = NOT_READY;
  int frame_id = -1;
  std::chrono::steady_clock::time_point timestamp{};
  Attitude attitude{};
  std::list<auto_aim::Armor> armors;
  cv::Mat raw_view;  // Optional retained RAW8 source for Web/debug consumers.
  int bayer_layout = 1;
  CornerRefineFrameStats corner_refine{};
  BpuStageTimings timings{};
};

/// Single-model SZU2026 BPU detector. NV12 input is 640x480, outputs are
/// color(1,4,6300), armor(1,9,6300), keypoints(1,8,6300), all F32.
/// Source images use general letterbox geometry and retain their own frame metadata.
class BpuDetector final
{
public:
  explicit BpuDetector(
    const std::string & config_path, bool debug = false, const std::string & model = {});

  /// img: NV12 的 cv::Mat 视图（CV_8UC1, rows=h*3/2）
  /// 同步组合（约定流水为空时使用）：submit + 收取**本帧**结果（含首次调用）
  std::list<auto_aim::Armor> detect(const cv::Mat & img, int frame_count);

  /// ---- 异步流水接口（单线程交错调用；nv12 数据由调用方槽位管理，结果精修前不得覆写）----
  /// 时序：状态/几何检查 → 抽取+letterbox 到 staging（与 BPU 推理上一帧重叠）
  ///       → wait(上一帧)→存 pending → 拷入输入 ION → 提交本帧
  /// 也可把"wait(上一帧)→存 pending"提前到本帧预处理之前单独调用（见 collect()）。
  SubmitStatus submit(
    const cv::Mat & nv12, int frame_id, const Attitude & attitude,
    const std::chrono::steady_clock::time_point & ts);

  /// 通用 letterbox 的重采样后端：false = cv::resize（历史行为，默认）；true = 自写 NEON 定点。
  /// 两者几何等价、逐像素 ≤±1 LSB（对拍见 tests/nv12_resize_test.cpp）。
  void setResizeBackend(bool neon) { resize_neon_ = neon; }
  bool resizeBackendNeon() const { return resize_neon_; }

  /// cv::resize 后端使用的线程数（仅在这个大张量 letterbox 期间临时生效）。
  /// 默认 4：板端实测拐点（1→8 线程：lb 8.84 → 4.62 ms）。之所以要"临时"而不是全局，
  /// 是因为 OpenCV 线程池唤醒开销对**小 ROI 操作**是灾难（角点修正实测 0.5 → 14.4 ms）。
  void setResizeThreads(int n) { resize_threads_ = n > 0 ? n : 1; }
  int resizeThreads() const { return resize_threads_; }

  /// RAW8 camera path: retain the full-resolution Bayer frame for ROI consumers while feeding a
  /// half-resolution NV12 image to the existing model preprocessing pipeline.
  SubmitStatus submitRaw(
    const cv::Mat & raw, int bayer_layout, int frame_id, const Attitude & attitude,
    const std::chrono::steady_clock::time_point & ts);

  /// 单独收割在飞帧：wait(上一帧) → 存 pending（与 submit 第 4 步同一实现）。
  /// 用途：让调用方"先收割上一帧结果、再做本帧预处理"，使结果不必排在本帧 letterbox 之后
  /// 才被 decode/track（降低结果年龄）。代价：预处理不再与推理重叠，推理时长较大时会掉吞吐。
  /// 幂等：wait 成功后 in_flight_ 清零，collect()/submit() 谁先调用谁收割，重复调用安全。
  CollectStatus collect();

  /// 取已收割结果（submit 内部或 collect() 完成 wait 后才有 pending）；无 pending 返回 NOT_READY
  /// decode 与角点精修在此执行（与 BPU 推理下一帧重叠）
  DetectResult fetch();

  /// 排空：先 pending，再等待在飞帧并解码；全部排空后返回 NOT_READY
  DetectResult drain();

private:
  struct PendingFrame
  {
    bool valid = false;
    bool failed = false;  // 推理/释放失败（结果以 FAILED 态交付）
    int frame_id = -1;
    int slot = 0;  // 完成的输出组
    std::chrono::steady_clock::time_point timestamp{};
    Attitude attitude{};
    cv::Mat img_view;  // 原图 NV12 槽的 Mat 头（数据归调用方槽位）
    int src_w = 0, src_h = 0;
    cv::Mat raw_view;
    int bayer_layout = 1;
    BpuStageTimings timings{};
  };

  /// 收割在飞帧的唯一实现：submit 第 4 步与 collect() 共用（in_flight_ 互斥 → 先到者收割）
  CollectStatus harvest();

  /// 深大 2026 Infantry v8n 解码（3 输出 color/armor/kpt，F32，绝对像素坐标）
  /// nv12 用于第 ④ 级传统视觉判色（`color_cv_enable`）；src_w/src_h 由 nv12 推导
  std::list<auto_aim::Armor> decodeSzu2026From(int slot, const cv::Mat & nv12);
  cv::Mat roi_nv12_to_bgr(const cv::Mat & nv12, const cv::Rect & box) const;
  /// 同上，但回传实际生效的裁剪矩形（已与画面求交 + 偶对齐）。
  /// 传统判色需要它把 `Armor::points`（源图坐标）平移到 ROI 局部坐标，
  /// 否则条带采样网格会把角点当成 ROI 内坐标用，整块板被错位采样。
  cv::Mat roi_nv12_to_bgr(const cv::Mat & nv12, const cv::Rect & box, cv::Rect & roi) const;
  void restoreRawGeometry(DetectResult & result, const PendingFrame & frame) const;
  void refineCorners(DetectResult & result, const PendingFrame & frame);
  /// 目标级多帧颜色滞回：按 IoU≥0.3 关联 color_mem_，颜色切换需连续 color_vote_frames_ 帧
  /// 一致才生效；返回本帧最终采用的 color_id。仅此模型路径调用。
  int stabilizeColorByHistory(const cv::Rect & box, int color);
  /// 该框是否已有关联的颜色历史（IoU≥0.3）。门限丢弃只对"新目标"生效：已确立颜色的目标
  /// 宁可沿用历史色，也不因单帧低置信而消失（防漏掉真敌人）。
  bool hasColorHistory(const cv::Rect & box) const;

public:
  /// 最近一次主机交接耗时 ms（wait(上一帧) 返回 → 本帧提交完成；评审定义⑥）
  double lastHandoffMs() const { return last_handoff_ms_; }
  /// 最近一次 letterbox 重采样耗时 ms（诊断吞吐用）
  double lastLetterboxMs() const { return lb_ms_; }
  /// 最近一次解码耗时 ms
  double lastDecodeMs() const { return decode_ms_; }
  struct CornerRefineStats
  {
    uint64_t attempts = 0;
    uint64_t successes = 0;
    double average_ms = 0.0;
    double mean_shift_px = 0.0;
    /// ROI 取图/转换（均值 ms）与 ROI 面积分布 —— 判"成本是否由 ROI 面积主导"用
    double roi_convert_average_ms = 0.0;
    double roi_area_average = 0.0;
    uint64_t roi_area_min = 0, roi_area_max = 0;
    /// 性能剖析（SP_RDK_CORNER_PROF=1）：一次尝试的三段均值（ms）
    double threshold_average_ms = 0.0;
    double contours_average_ms = 0.0;
    double minarea_average_ms = 0.0;
  };
  CornerRefineStats cornerRefineStats() const;
  struct FrameDiagnostics
  {
    int frame_id = -1;
    CornerRefineFrameStats corner_refine{};
    BpuStageTimings timings{};
  };
  /// 最近一次交付结果的帧级诊断；同步 detect() 后亦可读取。
  const FrameDiagnostics & lastFrameDiagnostics() const { return last_frame_diagnostics_; }
  /// 模型输入尺寸（NV12 网络输入宽/高；离线取证工具据此识别"模型输入尺寸直通"帧）
  int inputWidth() const { return model_ ? model_->inputW() : 0; }
  int inputHeight() const { return model_ ? model_->inputH() : 0; }

  /// 颜色取证记录（**debug_ 为真时**逐条填充，供 bpu_smoke_test
  /// 批量取证模式导出 CSV；生产链路 debug_=false 时恒为空，无额外开销）。
  struct ColorProbe
  {
    cv::Rect box{};              // 保留框（源图坐标系）
    float conf = 0.f;            // 检测置信度（armor 头 max）
    float ch[4] = {0, 0, 0, 0};  // 框内聚合后的 4 通道得分（conf 加权均值，用于定色）
    int anchor_best = 0;         // 仅保留 anchor 的裸 argmax 通道
    int agg_best = 0;            // 聚合后 argmax 通道
    int anchors = 0;             // 参与聚合的候选 anchor 数
    int disagree = 0;            // 自身 argmax 与聚合结果不一致的 anchor 数
    int color = -1;              // 最终 color_id（0=blue / 1=red / -1=丢弃）
    float score = 0.f;           // 门限判据：逐通道 max 中冠军通道的得分（最强 anchor 证据）
    float margin = 0.f;          // 门限判据：逐通道 max 的 top1 - top2
    bool gated = false;          // 被置信度/margin 门限判为不可信
    bool voted = false;          // 被多帧滞回改写
    // ---- 第 ④ 级：传统视觉判色与仲裁（color_cv_enable=false 时恒为默认值）----
    int model_color = -1;   // 仲裁**前**模型颜色头的结论（-1 = 模型判白/紫/丢弃）
    int cv_color = -1;      // 传统判色结论（-1 = UNKNOWN，证据不足）
    float cv_margin = 0.f;  // 红蓝归一化票差 [-1,1]，正=偏红（UNKNOWN 时也有值，供分析）
    int cv_pixels = 0;      // 有效（未削顶/未低饱和）像素数
    /// 仲裁状态：0=CV 关闭 / 1=CV UNKNOWN→用模型 / 2=CV 与模型一致 /
    ///           3=CV 有效且覆盖模型 / 4=模型判白紫、被 CV 救回
    int cv_state = 0;
  };
  const std::vector<ColorProbe> & lastColorProbes() const { return color_probes_; }

private:
  double last_handoff_ms_ = 0.0;

  std::unique_ptr<HbDnnModel> model_;
  double score_threshold_ = 0.5;
  double nms_threshold_ = 0.3;
  double min_confidence_ = 0.6;
  bool debug_ = false;
  /// 网络角点的传统视觉后修正（yaml `use_traditional`，缺省 false）。
  bool use_traditional_ = false;
  /// 精修取图走零拷贝 Y 平面（缺省 true；SP_RDK_CORNER_LUMA=0 回退彩色转换路径）
  bool corner_luma_ = true;
  auto_aim::ArmorCornerRefiner corner_refiner_;
  uint64_t corner_attempts_ = 0;
  uint64_t corner_successes_ = 0;
  double corner_ms_total_ = 0.0;
  double corner_shift_total_ = 0.0;
  // 角点精修剖析累计（P0 用；见 cornerRefineStats）
  double corner_roi_convert_total_ = 0.0;
  double corner_roi_area_total_ = 0.0;
  uint64_t corner_roi_area_min_ = 0, corner_roi_area_max_ = 0;
  double corner_threshold_total_ = 0.0;
  double corner_contours_total_ = 0.0;
  double corner_minarea_total_ = 0.0;
  FrameDiagnostics last_frame_diagnostics_{};
  std::vector<uint8_t> staging_;  // 抽取/letterbox 普通内存（wait 前填充，与推理重叠）
  // Letterbox geometry is fixed for one source stream. A changed size is rejected.
  int stream_width_ = 0, stream_height_ = 0;
  double lb_scale_ = 1.0;  // 源 -> 网络输入 的缩放系数
  int lb_pad_x_ = 0;       // letterbox 水平 padding
  int lb_pad_y_ = 0;       // letterbox 垂直 padding
  // 分阶段耗时（最近一次，debug 用；诊断吞吐瓶颈）
  double lb_ms_ = 0;             //   letterbox 重采样
  double decode_ms_ = 0;         //   本帧解码
  PendingFrame pending_;         // 已完成待 fetch 的帧结果
  PendingFrame last_submitted_;  // 最近一次已提交（在飞）帧的元数据
  bool in_flight_ = false;       // BPU 上是否有未完成任务
  int last_frame_id_ = -1;       // 已提交的最大帧号（防重复 submit）

  // 通用 letterbox 的重采样后端与其系数表（几何恒定 → 只建一次；见 setResizeBackend）
  bool resize_neon_ = false;
  int resize_threads_ = 4;
  std::unique_ptr<ResizeTables> lb_tables_y_, lb_tables_uv_;

  // ---- 颜色判定（模型路径读写；配置键缺失时全部为"关闭"，行为与改前一致）----
  bool color_aggregate_ = false;        // ① 框内多 anchor 颜色聚合
  double color_min_score_ = 0.0;        // ② 聚合后冠军得分门限（0 = 不启用）
  double color_min_margin_ = 0.0;       // ② 聚合后 top1-top2 门限（0 = 不启用）
  bool color_gate_drop_ = false;        // ② 门限不达标时：true=丢弃，false=沿用聚合 argmax
  bool color_binary_fallback_ = false;  // 白/紫占优时退回蓝红中较大者（否则维持旧行为丢弃）
  int color_vote_frames_ = 0;           // ③ >1 时启用多帧滞回（连续 N 帧同色才允许换色）
  // ---- ④ 传统视觉判色（配置键缺失时 enable=false，行为与改前一致）----
  /// 是否启用传统视觉判色并与模型颜色仲裁（yaml `color_cv_enable`，缺省 false）
  bool color_cv_enable_ = false;
  /// 传统判色参数（yaml `color_cv_*` 键；键缺失即用 struct 默认值）
  CvColorParams color_cv_params_{};
  /// 目标级颜色记忆（IoU 关联；每帧按当前检出重建，容量随检出数自然收敛，无内存增长）
  struct ColorMemory
  {
    cv::Rect box{};
    int color = 0;         // 已确立的 color_id
    int streak = 0;        // 该颜色连续出现帧数
    int other = 0;         // 与已确立颜色不同的连续帧数
    bool matched = false;  // 本帧已被某个检出占用（一帧内一项只关联一个目标）
  };
  std::vector<ColorMemory> color_mem_;       // 上一帧的记忆
  std::vector<ColorMemory> color_mem_next_;  // 本帧重建中的记忆
  std::vector<ColorProbe> color_probes_;     // 本帧取证记录（debug_ 为真时填充）
};

}  // namespace bpu

#endif  // BPU__BPU_DETECTOR_HPP_
