# Aquila-RMVision

Aquila 战队基于同济 SuperPower [sp_vision25](https://github.com/TongjiSuperPower/sp_vision_25)
开发的 RDK X5 装甲板自瞄项目。
生产目标是 **RDK X5 + 海康 MV-CS016-10UC + 海康官方 6 mm 镜头 + BPU**，
只保留装甲板检测、跟踪与 MPC 规划，以及 Web 调试和相机标定。

当前版本暂不对接实体 MCU：`planning_only: true` 是启动要求，姿态源只有 `none/replay`，
不会打开控制串口。未完成新相机标定或没有姿态时仍可检测和预览，三维跟踪与规划不启用。

```bash
# 开发机：无需 BPU/MVS SDK 的核心回归
cmake --preset host-tests
cmake --build --preset host-tests
ctest --preset host-tests

# 开发机：交叉编译与 ABI 门禁
scripts/rdk-build.sh

# 板端：唯一运行配置，浏览器访问 http://板卡地址:8315
./scripts/run.sh configs/auto_aim.yaml
```

上游代码的版权与 MIT 许可保留于 [LICENSE](LICENSE)；模型和海康 SDK 的来源及适用条款
分别见 `assets/manifest.json` 与 `third_party/hikrobot/SOURCE.md`。

首次运行先读[构建部署手册](docs/operations/runbooks/rdk_cross_build.md)。
海康 SDK 必须包含 USB3 传输层等运行期依赖，只有一份 `libMvCameraControl.so` 不代表安装完整。

| 需求 | 文档 |
|---|---|
| 全部文档与目录约定 | [docs/README.md](docs/README.md) |
| 运行、Web、故障处理 | [use.md](use.md) |
| 线程与数据流 | [架构](docs/design/architecture.md) |
| 相机像素、模型规格与权重来源 | [相机与模型](docs/reference/camera_and_model.md) |
| 内参、手眼标定 | [标定手册](docs/operations/runbooks/calibration.md) |
| 暂未接线的 MCU 边界 | [云台领域接口](docs/reference/gimbal_protocol.md) |
| 开发约束、提交与推送 | [AGENTS.md](AGENTS.md) |
| 本次迁移与已知验证边界 | [log.md](log.md) |

模型沿用本仓 SZU2026 的地平线量化产物，不使用 OpenVINO 权重或 CPU 推理回退。
开发机只负责构建和离线测试，生产程序只支持 aarch64。

现役模型已随仓库提交，普通 `git clone` 即可取得 `assets/manifest.json` 指定的权重。
首次使用或更新后执行 `python3 scripts/check-assets.py`，核对模型与 SDK 文件的 SHA256。
