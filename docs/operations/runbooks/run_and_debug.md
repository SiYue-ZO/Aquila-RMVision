# 板端运行与 Web 调试

> 状态: 现役 | 适用平台: RDK X5 | 依据: commit f3971e4（迁入的精简链路；实测证据注明来源快照） | 最后核对: 2026-12-29

前置：完成[构建部署](rdk_cross_build.md)，板端工程根目录内有 `build/`、`configs/`、
模型和完整海康运行时。日常不在 X5 本地编译，不使用旧平台配置或相机 SN 表。

## 库路径与相机权限

直接运行 `build/` 内的探针、BPU 检查或标定程序前，每个终端先在工程根目录设置：

```bash
export LD_LIBRARY_PATH="$PWD/third_party/hikrobot/lib/arm64${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
```

`scripts/run.sh` 已自动设置同一路径。主程序的 ELF RPATH 不能代替 MVS 内部运行期加载库的搜索路径。

普通运行用户应在 `video` 组。板端首次设置 USB 权限：

```bash
id -nG
./scripts/setup-camera-permissions.sh
```

若不在 `video` 组，先由管理员执行 `sudo usermod -aG video sunrise` 并重新登录。
安装脚本只为海康 USB VID/PID `2bdf:0001` 写入 `video` 组、0660 权限的 udev 规则并刷新；
这一步需要 sudo，探针和主程序随后以普通用户运行，不需要用 root 启动或全局放开所有 USB 权限。

## 先核对设备，再起程序

```bash
lsusb
./build/camera_probe
./build/camera_probe configs/auto_aim.yaml --frames 30 --timeout 15
./scripts/run.sh configs/auto_aim.yaml
```

无配置的探针只枚举；带配置的探针会打开相机并验证连续取帧，运行后释放设备。
检查型号、SN、实际宽高、stride、CFA、曝光、timestamp_source 和 grab_strategy。
相机为空或多台而没有明确 SN 时先解决设备选择，不用枚举顺序凑出能启动的配置。

运行配置默认 `planning_only: true`、`auto_fire: false`、`pose.mode: none`。
当前版本不支持实体 MCU 发送，设置 `planning_only: false` 会直接报错。
`calibration.enabled: false` 的单位矩阵是占位，不是海康 6 mm 实测内参。

有限时长与离线诊断快照：

```bash
./build/standard_rdk configs/auto_aim.yaml --duration 30 --dump records/diagnostic.json
```

`--dump` 输出状态 JSON，并在收到首个有效结果时保存同名 `.nv12` 与 `.frame.json`。
后者包含图像几何、检测角点与时间来源，重放时必须使用这些真实值。
退出使用 Ctrl+C，等待相机、规划和 Web 线程清理；不在另一终端同时打开采集标定程序。

用实际保存的几何做板端离线 BPU 对拍，不在示例里写死另一台设备的宽高：

```bash
python3 - <<'PY'
import json
import subprocess
from pathlib import Path
prefix = Path('records/diagnostic.json')
meta = json.loads(Path(str(prefix) + '.frame.json').read_text())
subprocess.run(['./build/bpu_check', 'configs/auto_aim.yaml', str(prefix) + '.nv12',
                str(meta['width']), str(meta['height'])], check=True)
PY
```

该检查对同帧重复推理并与保存的检测元数据对拍；若换过模型、像素口径或阈值，
先解释差异再更新基线，不能只把期望结果改成新输出。

## 浏览器入口

访问 `http://板卡IP:8315`。本次联调地址为 `http://192.168.6.109:8315`，
局域网地址变化时以实际板卡为准，不把地址写死进算法配置。

| 路由 | 含义 |
|---|---|
| `/` | 轻量只读页面，原图/叠加切换、状态和规划信息 |
| `/stream` | 原图 MJPEG |
| `/stream?overlay=1` | 检测与有效跟踪/规划叠加 MJPEG |
| `/status` | 相机、BPU、姿态来源、标定状态、帧龄与预览计数 JSON |
| `/plan` | 规划参考、求解开销、目标/姿态年龄、最终输出状态与禁用原因 |

页面没有控制、开火或写配置按钮。默认 15 FPS，输出宽度不超过 640，
最多四个视频连接，第五个返回 503；这不是检测 FPS 上限。
客户端共享编码结果；慢客户端会被限时断开，必要时点“重连画面”。
状态路由不依赖相机有新图，设备故障时仍可读取。

## 常见状态与处理

| 现象/原因 | 判断与处理 |
|---|---|
| `lsusb` 有相机，探针打不开 | 检查完整 MVS USB3 传输层、库加载路径、udev/用户权限和设备是否被占用 |
| `camera_timeout` | 查看相机 error、重连与 overwritten 计数；相机恢复前目标已撤销 |
| 有检测框但没有三维预测 | 检查 `not_calibrated`、`calibration_geometry_mismatch`、`no_pose`；不能仅凭绿框缺失判断模型坏了 |
| `not_calibrated` | 先采集新设备内参与外参，不能启用占位参数绕过 |
| `calibration_geometry_mismatch` | SN、宽高、CFA 或翻转与已验收标定不一致，恢复原口径或重新标定 |
| `no_pose` | 当前 none 模式的预期结果；MCU 没有接入。replay 也会明确标记 simulated |
| `expired` | 源帧或姿态超出 TTL，检查处理时延、回放时间覆盖和时间来源 |
| `bpu_fault_restart_required` | 记录状态和日志，停止并排查模型/驱动；不要沿用旧目标或切 CPU 隐藏问题 |
| Web 无图，状态正常 | 看 preview encoded/errors、相机与 BPU 结果；确认没有四个其它视频连接，尝试重连 |
| 编码器降级 CPU | 对应层回退不影响 BPU；检查 VPU SDK、输入尺寸及实际板端日志，勿将 CPU JPEG 当 CPU 推理 |

## 验收记录

2026-12-29 已通过该板真实相机探针（SDK 3.2.0.3，SN DA5116210，1440×1080 RGGB，5 ms）。
初始 25 秒黑场基线完成 1684 次 BPU 结果、零推理失败、零检出，报告约 67.35 FPS，
帧龄快照约 30 ms。真实 VPU 日志为 640×480 MJPEG，未出现编码失败；
真实 Chrome 已通过该板页面、JPEG、状态/规划 JSON 与视图切换测试：

```bash
# 开发机运行，需要本机 Chrome/Chromium
python3 tests/debug_server_browser_smoke.py --url http://192.168.6.109:8315
```

随后完成实体红色 3 号识别、最终产物原始 NV12 在线/离线同帧对拍，以及 30 分钟持续运行。
持续测试中出现一次非注入断流并自动恢复，根因未定，不能称零故障稳定通过。
完整条件与结果见[本次板端验收](rdk_acceptance.md)；新标定、实时姿态与实体跟随未验收。

先完成 host 回归，再在板端至少做一轮 30 分钟运行，记录模型哈希、SDK 版本、相机 SN/口径、
曝光、实际 FPS、frame age、处理耗时、CPU/RSS、FD、线程和错误计数。
分别测 Web 开关，保持场景和配置一致。相机拔插与慢客户端测试后，确认状态更新和正常退出。
实际 MCU/实体运动不是本轮验收项，不能用模拟数据写为已完成。
