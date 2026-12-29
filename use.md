# 使用入口

> 状态: 现役 | 适用平台: RDK X5 | 依据: commit f3971e4（迁入的精简链路；实测证据注明来源快照） | 最后核对: 2026-12-29

首次准备与交叉编译见[构建部署](docs/operations/runbooks/rdk_cross_build.md)，
日常启动与 Web 见[运行调试](docs/operations/runbooks/run_and_debug.md)，
更换相机、镜头或安装后见[标定](docs/operations/runbooks/calibration.md)。

唯一设备配置为 `configs/auto_aim.yaml`；标定板参数单独放在
`configs/calibration_board.yaml`。没有按相机厂商、兵种或平台选择其它运行配置的步骤。

```bash
# 板端，工程根目录
export LD_LIBRARY_PATH="$PWD/third_party/hikrobot/lib/arm64${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
./build/camera_probe
./build/camera_probe configs/auto_aim.yaml --frames 30 --timeout 15
./scripts/run.sh configs/auto_aim.yaml
```

浏览器打开 `http://板卡IP:8315`，可切原图与检测/预测叠加。
设备断开、无姿态或未标定时，以 `/status` 和 `/plan` 的原因字段判断当前能力，
不要把没有三维绿框等同于 BPU 没有检测。

本轮 MCU 没有同步修改，程序始终只规划、不发实体控制命令。
`pose.mode: replay` 是模拟姿态，不代表云台已连通；手眼采集也不会生成虚假单位四元数。
