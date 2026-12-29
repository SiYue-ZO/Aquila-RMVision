#ifndef BPU__ARMOR_COLOR_CV_HPP_
#define BPU__ARMOR_COLOR_CV_HPP_

#include <opencv2/opencv.hpp>

namespace bpu
{

/// 传统视觉判色参数（对应 yaml `color_cv_*` 键；由调用方解析后传入）
///
/// 本模块**刻意不依赖 yaml-cpp / hb_dnn**：纯 OpenCV，便于在任意平台（NUC / NX / RDK）
/// 用合成图做单元测试，也便于当作独立算法验证。
struct CvColorParams
{
  /// 灯条条带宽度占装甲板宽度比例（左右各一条：左 = [inset, strip_frac]，
  /// 右 = [1 - strip_frac, 1 - inset]）。装甲板数字面板与两侧背景由此排除。
  double strip_frac = 0.30;
  /// 条带内缩比例（避开四点定位误差造成的边缘背景混入）
  double inset_frac = 0.04;
  /// 削顶剔除阈值：HSV 的 V >= 此值视为过曝（灯条核心三通道饱和，颜色信息已丢失）
  int max_value = 250;
  /// 低饱和剔除阈值：HSV 的 S < 此值视为白/灰（无颜色信息，例如白色数字面板）
  int min_sat = 40;
  /// 源图装甲板外接框高度下限（px）：更小的目标像素太少，直接判 UNKNOWN
  int min_box_h = 10;
  /// 有效（未剔除）像素的绝对下限：低于此值不判色
  int min_valid_px = 16;
  /// 有效像素占条带面积的最小比例
  double min_valid_frac = 0.05;
  /// 红/蓝归一化票差下限：|n_red - n_blue| / (n_red + n_blue)
  double min_vote_margin = 0.60;
};

/// 判色结果（valid=false 表示"证据不足 → 调用方回退模型颜色"，而不是"猜一个"）
struct CvColorVote
{
  bool valid = false;  // 证据是否充分
  int color = -1;      // 0=blue / 1=red（Armor 约定）；valid=false 时恒为 -1
  float margin = 0.f;  // (n_red - n_blue) / (n_red + n_blue)，[-1,1]，正=偏红
  int n_valid = 0;     // 未剔除的条带像素数
  int n_red = 0;       // hue 落在红域的票数
  int n_blue = 0;      // hue 落在蓝域的票数
  int n_other = 0;     // 有效但 hue 既非红也非蓝（黄绿灯光/色温漂移）
  int strip_px = 0;    // 条带总像素数（分母，诊断用）
  int src_box_h = 0;   // 源图装甲板外接框高度（诊断用）
};

/// 单条灯条条带上的采样网格（左/右各一条，共 2 * X * Y 个采样点）
///
/// 说明：本模块**不做透视矫正**。RDK X5 实测（156x36 ROI、单核）：
///   warp 方案 = 2x warpPerspective 156us + cvtColor(BGR2HSV) 29us + 2x getPerspTrans 9us
///   ≈ 195us/目标，且 warp 输出固定 32x48 —— 与目标大小无关，是纯浪费；
///   稀疏采样方案 ≈ 15us/目标，无 Mat 分配。本模块只需色相统计，不需要矫正后的图像。
constexpr int kCvSamplesX = 7;
constexpr int kCvSamplesY = 24;
/// 采样点上限（= 左右条带 × X × Y），用于固定数组，避免逐目标堆分配
constexpr int kCvMaxSamples = 2 * kCvSamplesX * kCvSamplesY;
/// 采样网格纵向内缩比例（避开装甲板上下的背景，条带本身已横向内缩）
constexpr double kCvRowInsetFrac = 0.10;

/// 条带采样几何（由 4 角点推导）：与"从哪里取色"无关，故 BGR / NV12 两条路径共用
struct CvColorGrid
{
  bool ok = false;      // 几何检查（目标尺寸 / 条带宽度）是否通过
  int src_box_h = 0;    // 装甲板外接框高度（与传入 pts 同一坐标系）
  int n_points = 0;     // 实际采样点数（统计分母）
  cv::Point2f pts[kCvMaxSamples];
};

/// 由装甲板 4 角点推导条带采样网格（坐标系与传入 pts 一致）
CvColorGrid buildArmorColorGrid(const cv::Point2f pts[4], const CvColorParams & params);

/// 按网格统计颜色票：samples[i] 必须对应 grid.pts[i] 处的 BGR 取值
CvColorVote tallyArmorColorVotes(
  const CvColorGrid & grid, const cv::Vec3b * samples, const CvColorParams & params);

/// 基于 HSV 统计的装甲板灯条判色（BGR 源版本：逐点双线性取色）
///
/// roi_bgr  : BGR 图（整帧或装甲板外接框裁剪均可）
/// pts_local: 装甲板 4 角点在 roi_bgr **局部坐标系**下的位置，
///            顺序 = [左上, 右上, 右下, 左下]（即 Armor::points 的顺序）
///
/// 流程：
///   ① 由 4 角点线性插值出左右两条**灯条条带**（内缩 inset_frac，宽度 strip_frac）
///   ② 条带四边形上取 X x Y 稀疏网格点，逐点双线性取 BGR（不做透视矫正）
///   ③ 整数运算直接求 HSV，剔除削顶（V >= max_value）与低饱和（S < min_sat）采样点
///   ④ 按 hue 分箱计红票 / 蓝票，票差与有效采样点数同时达标才输出颜色
///
/// 设计要点：**宁可返回 UNKNOWN，也绝不猜**。现场"蓝色被识别成红色"的代价远高于
/// 一次 UNKNOWN（UNKNOWN 会回退模型颜色或沿用滞回历史色）。
///
/// 已知失效模式（返回 UNKNOWN，安全降级）：
///   - 灯条整条过曝削顶（曝光过长/极近特写）→ 有效像素不足
///   - 目标过小（远距离）→ 低于 min_box_h
///   - 极端白平衡/色温漂移 + 灯条色相被冲淡 → 票差不足
CvColorVote voteArmorColorBgr(
  const cv::Mat & roi_bgr, const cv::Point2f pts_local[4], const CvColorParams & params);

/// NV12 源版本：直接在 NV12 上按网格**稀疏取点**（Y + 成对 UV → BGR，BT.601 limited range）
///
/// 存在的意义：BpuDetector 的输入本来就是 NV12 且复核默认关闭。先把整块 ROI 转成 BGR
/// （实测 74us/目标 @156x36，且开销随目标面积增长）再取几百个点，是纯粹的浪费；
/// 本入口只取需要的点，实测 ~15us/目标（含 NV12→BGR 逐点换算）。
///
/// nv12   : CV_8UC1，rows = h*3/2，cols = w（与 roi_nv12_to_bgr 的输入约定一致）
/// pts_src: 装甲板 4 角点，顺序同上，但为**源图（NV12）坐标系**
CvColorVote voteArmorColorNv12(
  const cv::Mat & nv12, const cv::Point2f pts_src[4], const CvColorParams & params);

}  // namespace bpu

#endif  // BPU__ARMOR_COLOR_CV_HPP_
