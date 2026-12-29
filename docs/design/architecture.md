# 单相机 RDK X5 架构

> 状态: 现役 | 适用平台: RDK X5 / 开发机测试 | 依据: commit f3971e4（迁入的精简链路；实测证据注明来源快照） | 最后核对: 2026-12-29

本工程只维护海康 MV-CS016-10UC、BPU 与装甲板任务。默认配置
`configs/auto_aim.yaml`，生产程序 `standard_rdk`。开发机可编译核心回归，不提供生产推理入口。
MCU 适配尚未实现；`planning_only=false` 会在启动时被拒绝。

## 数据流与所有权

```mermaid
flowchart LR
  C[海康 SDK 采集线程] -->|拥有数据的 RAW8| F[最新帧邮箱]
  F --> V[视觉线程：NV12 / BPU / 角点精修]
  P[none 或模拟姿态 replay] --> V
  V -->|标定与姿态有效时| T[Solver / Tracker / Target]
  T --> M[规划线程 / TinyMPC]
  V --> S[原图与叠加快照]
  S --> J[单一预览编码线程]
  J --> H[HTTP 客户端共享最新 JPEG]
  V --> R[状态 JSON]
  M --> R
  R --> H
```

相机工作线程是 SDK 句柄唯一拥有者。SDK buffer 在归还前复制，发布的 `CameraFrame`
不依赖 SDK 原指针。容量为 1 的帧邮箱满时覆盖旧帧，消费者可以超时和停止；
积压不应把检测变成处理很久以前的录像。

视觉线程持有检测器、Solver 和 Tracker。全幅 RAW8 转一次 NV12，BPU 输入经过通用
letterbox；颜色仲裁与角点精修使用原始像素。两个源帧槽与各自姿态、时间戳绑定，
按已接受帧号取模，不能在 BPU 结果消费前覆盖。

BPU 的异步接口是同一线程内交错调用：本帧 CPU 预处理与上一帧 BPU 任务重叠，
再收割、提交和解码。它不是多个调用线程共享一个检测器；底层只有一个在飞推理任务。
结果分 `OK / NOT_READY / FAILED`，`OK` 且空列表才表示真实零检测。

Tracker 内部维护一个目标，普通目标 11 维、前哨站 12 维状态，保留平衡与前哨几何。
图像中心使用实际帧尺寸。Planner 持有目标副本，按状态时间外推，输出领域 `Plan`，
不包含串口结构体。核心算法不链接海康 SDK 或 MCU 通信库。

## 有效性与降级

| 状态 | 运行行为 |
|---|---|
| 无标定或标定指纹不符 | 继续检测与预览，禁止三维跟踪和规划 |
| `pose.mode: none` | 明确无姿态，不合成实机单位四元数 |
| `pose.mode: replay` | 显示模拟来源，按主机 steady_clock 查询回放姿态 |
| 相机读超时/掉线 | 清目标、重置跟踪状态、显示故障，采集线程负责有界重开 |
| 推理失败 | 不当作真实零检测，清目标并记录失败 |
| BPU 进入 faulted | 撤销旧目标，状态提示需要重启；仍可发布相机诊断预览 |
| 长期没有新结果 | 规划线程自行按目标/姿态 TTL 撤销，不能等下一帧才发现过期 |

默认 `target_ttl_ms=100`；过期检查在规划前后都执行。`ControlLoop` 对外状态区分
`planned_control/planned_fire` 与最终 `control/fire`。本轮实体发送能力不存在，
最终控制和发射始终为 false，具体接口见[云台领域契约](../reference/gimbal_protocol.md)。

## Web 与退出

Web 与云台模式无关，没有 MCU 也能显示相机。视觉线程只按预览预算发布独立快照，
Solver 重投影在视觉线程完成，编码/HTTP 线程不持有 Solver 或相机句柄。
单生产者限频缩放和编码原图/叠加两视图；最多四个视频客户端共享编码结果，
慢读连接有写超时，各自按帧序号跳帧，不能偷走另一连接的新帧。

停止时先撤销目标，再唤醒并停止采集、规划、编码和 HTTP 等待，shutdown 客户端套接字并 join。
HTTP 短连接线程及时回收，不能只在进程退出时清理。
串行图像与 TBB 线程池约束见[运行时约束](../pitfalls/runtime_constraints.md)。

## 配置与可复现性

设备参数与标定结果只有一份运行配置；标定板文件不重复设备键。
`calibration.intrinsics_validated` 只说明内参经独立复核，可以进入手眼解算；
完整三维链路还要求实际外参、安装轴与指纹验证后的 `calibration.enabled`。
配置改动需要重启，没有 Web 热调参或课程服务。
模型是仓内 SZU BPU 产物，所有部署 ELF 必须通过 ABI 门禁；
模型哈希和 MVS 运行期依赖还要分别验证。
运行、标定和部署命令见[操作手册](../operations/runbooks/run_and_debug.md)。
