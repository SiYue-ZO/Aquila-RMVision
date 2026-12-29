# 文档索引

> 状态: 现役 | 适用平台: RDK X5 / 开发机 | 依据: commit f3971e4（迁入的精简链路；实测证据注明来源快照） | 最后核对: 2026-12-29

Aquila-RMVision 基于同济 SuperPower sp_vision25，只维护一套 RDK X5、海康与 BPU 装甲板链路。根入口见 [README](../README.md)，
开发约束见 [AGENTS](../AGENTS.md)，变更与验证边界见 [log](../log.md)。

| 文档 | 内容 |
|---|---|
| [架构](design/architecture.md) | 单相机线程、帧所有权、检测/规划/Web 边界与故障处理 |
| [坐标约定](design/coordinates.md) | 当前计算链、点序、单位与重投影验证 |
| [坐标数学附录](design/coordinates_derivation.md) | 针孔、畸变、旋转、雅可比、弹道和手眼推导；不提供实机参数 |
| [相机与模型](reference/camera_and_model.md) | 海康 RAW8、SDK、CFA、现役 BPU 权重与解码规格 |
| [云台领域接口](reference/gimbal_protocol.md) | 本轮无 MCU 线协议，none/replay、时间与命令有效性契约 |
| [交叉构建与部署](operations/runbooks/rdk_cross_build.md) | 工具链、MVS、sysroot、ABI 门禁与板端部署 |
| [运行与 Web 调试](operations/runbooks/run_and_debug.md) | 探针、启动、快照、浏览器预览与错误原因 |
| [本次板端验收](operations/runbooks/rdk_acceptance.md) | 实拍、耐久、USB 恢复、性能条件与未验收边界 |
| [标定](operations/runbooks/calibration.md) | 纯相机内参采集、离线手眼、口径指纹和验收限制 |
| [运行时约束](pitfalls/runtime_constraints.md) | 时间基、缓冲生命周期、TBB、最新帧与旧目标撤销 |
| [提交规范](guides/commit-conventions.md) | 中文主题、作用域、三态验证、提交同步与推送红线 |

## 目录约定

| 目录 | 放什么 |
|---|---|
| `design/` | 当前架构、算法和数学推导 |
| `reference/` | 设备/模型规格与跨系统接口，注明版本或来源 |
| `guides/` | 教学与团队开发规范 |
| `operations/runbooks/` | 可照抄执行的准备、运行、部署和标定步骤 |
| `pitfalls/` | 现象、根因、约束和避免办法 |

不另留失效运行入口、多相机/打符指南或无法区分现役的历史 archive。
旧源码与文档的完整快照保全在仓外，有效经验合并到现役文档。

## 维护规则

1. 新文档先确定体裁，补入本索引，头部注明状态、平台、依据和最后核对日期。
2. 可点击链接按当前文件的相对路径写；正文及源码注释中的路径用仓库根相对 `docs/…`。
3. 行号会漂移，优先使用文件和符号名；必须给行号时写明基于哪个 commit。
4. 对数学成立、软件测试通过、板端运行通过、实体闭环通过分别留证，不互相替代。
5. 移动、删除或改名后运行 `python3 scripts/check-docs-refs.py --strict`；保持文件原行尾，
   不因编辑中文注释重排全部配置。
