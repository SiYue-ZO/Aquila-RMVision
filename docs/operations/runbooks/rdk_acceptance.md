# 2026-12-29 精简版板端验收

> 状态: 现役 | 适用平台: RDK X5 / 开发机 | 依据: commit f3971e4（迁入的精简链路；实测证据注明来源快照） | 最后核对: 2026-12-29

## 验收范围与环境

只验收单海康相机、RAW8→NV12、仓内 BPU 模型、只读 Web 与标定工具的软件链路。
MCU 工程未修改、未刷写，没有实体串口输出或云台运动。实际新内参、手眼和实体跟随未验收；
默认配置保持未标定、无姿态，只检测和预览。合成算法测试不等同于实体闭环。

| 项目 | 本次条件 |
|---|---|
| 板卡 | RDK X5，Ubuntu 22.04.5，aarch64，glibc 2.35，约 6.9 GiB RAM |
| 相机 | MV-CS016-10UC，SN DA5116210，1440×1080，BayerRGGB8，曝光 5000 μs |
| 镜头 | 用户指定海康官方 6 mm；软件不识别镜头型号或代替实测标定 |
| 时间基 | host_receive；设备 ticks 未映射，帧龄不包含曝光至主机接收的全部延迟 |
| 海康 SDK | 3.2.0.3；固定来源及逐文件校验见 `third_party/hikrobot/manifest.json` |
| 模型 | `assets/szu2026_infantry_B_splitout_nv12.bin`，640×480 NV12 输入 |
| 模型 SHA256 | `d19a820aab67e8cd306cac26ca5afde45c4da165f34dd1cd0fd0bde7a8d4fff0` |
| Web | 8315，15 FPS，最大宽度 640，实际 VPU MJPEG 640×480 |
| 构建 | 开发机 GCC 11.3.1 交叉编译，使用从本板同步的 sysroot |

实际取帧与主程序均使用普通用户 `sunrise`；USB 权限限定为海康 VID/PID 和 video 组。
目标为用户放置的实体红色 3 号装甲板；曾观察到置信度约 0.93–0.96。
这证明该场景下确实检出目标，不是准确率、距离范围或不同光照下泛化能力评估。

## 开发机验证

```bash
cmake --preset host-tests
cmake --build --preset host-tests
ctest --preset host-tests
scripts/rdk-build.sh
python3 -B tests/build_gates_test.py
python3 scripts/check-assets.py
python3 scripts/check-docs-refs.py --strict
```

- 最终代码 16/16 CTest 通过，覆盖像素、颜色、角点、跟踪/规划、姿态回放、
  命令有效性、帧所有权、标定指纹与 Web 生命周期。
- 6 组构建门禁负例通过，覆盖缺清单/缺 sysroot、错误 ELF、架构/ABI/RPATH 和资产损坏。
- 6 个生产程序与 5 个 SDK ELF、递归 248 个依赖文件通过 aarch64/符号版本/缺库/RPATH 门禁。
- 模型和 SDK 固定文件集的 SHA256 通过；文档严格引用检查通过。
- Web、像素与核心模块的 ASan/UBSan 检查通过；真实 Chrome 的合成服务及本板服务烟测通过。

内参工具另用当前 `calibration/calibrate_camera.cpp` 在开发机独立编译并完成 CLI 端到端验证：
16 张 1440×1080 合成透视棋盘全部可用，RMS 0.1087 px，已知 fx/fy 的相对误差
分别为 0.0341%/0.0179%，主点误差 x/y 为 2.956/0.406 px。候选仍为未验证、未启用。
生成器、真值、命令输出留在本机 `records/calibration_synthetic_review/`，明确标注合成数据；
此结果只证明软件流程可运行，不能作为本机海康实测内参。

## 板端运行证据

初始 25 秒黑场运行产生 1684 次 BPU 结果、0 推理失败、0 检出，状态报告约 67.35 FPS。
随后用户移除遮挡并放入装甲板，真实图像和检测框已核对；不能将初始黑场当作模型识别失败。

持续测试命令：

```bash
./scripts/run.sh configs/auto_aim.yaml --duration 1800 --dump records/soak-summary.json
python3 scripts/collect-runtime.py --pid <本次主进程PID> \
  --duration 1800 --output records/soak-samples.jsonl
```

持续测试的 `standard_rdk` SHA256：
`26b77c9fc85247df0c03e13abd3e0cca1c2fcae27bf2683e2f3fe39b5417da9a`。
该测试开始后又加入了规划配置及诊断写盘校验，因此最终产物另外部署并做有限运行与离线对拍，
不将早先二进制的持续测试冒充最终字节完全相同的产物。

运行窗口为 22:37:50 至约 23:07:52（CST），主进程与采样器均自行退出，
最终状态落盘，累计 119493 次 BPU 结果、89949 次装甲板检出，BPU 失败 0、编码失败 0。
检出次数不是独立样本数；中途从黑场变为有目标，后段目标又不再亮起，不能据此计算召回率。
应用累计 FPS 为 66.38，包含启动、主动断开和下述非注入断流。

采样器比主进程晚约 138 秒启动，828 个样本覆盖后续 1663 秒，采样错误 0。
正常区间统计剔除视频客户端连接样本，以及两次断流前后各 15 秒；保留 667 个样本。
区间 FPS 中位数 65.65；帧龄 p50/p95 为 31.45/34.37 ms，
视觉循环处理耗时 p50/p95 为 14.72/16.32 ms，CPU 中位数 238%（约 2.38 个核）。
全程 RSS 为 136656–143712 KiB，末五分钟正常样本为 143596–143712 KiB；
同段 FD 为 53，线程中位数 38，温度传感器全程最高 79.294 ℃。
这些是该场景与镜像的观测结果，不作为不同现场的性能承诺。

故障注入仅对相机 USB 节点做逻辑断开并恢复，没有断开整机 USB 控制器。
同一 PID 存活，状态变为 offline、检测清空、最终 control/fire 为 false；
恢复后自动重开相机并继续 BPU 识别。`reconnects` 从 1 到 2，初次打开计入 1。
这是 USB 逻辑断开恢复验证，不能替代物理插头、供电扰动或长线缆测试。

**持续测试出现一次非注入断流，不能标为零故障稳定性通过。**
约 23:03:36 后无新帧，23:03:38 的采样显示 offline，23:03:42 已恢复，
`reconnects` 最终为 3。相机只有连续 2 秒无有效帧才重开，100 ms 轮询超时不会单独重开。
内核在 SDK 停流/关闭阶段报告 USB reset，不能据此证明 USB 是先发原因；
目前无法区分相机、SDK、USB 或应用侧根因。程序自动恢复与输出撤销行为通过，
硬件链路长期无断流仍需后续定位，原始 SDK 和内核日志一并保留。
满速采集实为约 195.7 FPS、RAW 负载约 304 MB/s；限帧 100 FPS 可作为后续单变量对比，
本轮未临时改默认帧率，也未将满速测试结果用于宣称限帧已修复问题。

Web 验证包括四视频连接、第五连接 503、慢读超时、连接回收、停止与重启。
本次额外拒绝计数来自主动连接上限测试。真实 Chrome 已核对 JPEG、状态/规划 JSON、
原图/叠加切换和 JavaScript 无异常。

最终部署的 `standard_rdk` SHA256：
`cc8bb6c7a68e3f41ae64118b766b38619907bc36e2633e2b15fed45fc650b166`。
最终产物 Web 开启运行 30 秒产生 1899 次 BPU 结果，关闭运行 25 秒产生 1627 次结果，
两次均检出实体红色 three，推理/编码失败 0，无相机重开，进程返回 0。
运行总墙钟约 34.12/29.10 秒，包含 SDK 初始化和资源清理。
**最终保存的 1440×1080 原始 NV12 同帧对拍通过**：两次离线结果一致，
且与在线保存的角点、类别、颜色和置信度一致（本帧红色 three，0.96751）。
对应证据为 `final.json.nv12`、`final.json.frame.json` 与 `final-offline.json`。

短时区间 FPS 中位数 Web 开/关约 66.32/68.78，帧龄中位数 30.61/29.80 ms，
CPU 中位数约 237.3%/229.3%，RSS 中位数 137588/130028 KiB。
两组使用相同口径、曝光和模型，均为有目标场景，Web 开启组还完成了浏览器烟测与短暂离线检查；
这是短时运行观察，不是隔离全部干扰、重复多轮的严格基准，也不据此承诺固定 Web 开销。

最终产物的真实 Chrome 再验通过。另将保存的有目标 JPEG 预览转换为 640×480 NV12 后，
最终 `bpu_check` 两次推理一致，红色 three 置信度 0.97444。
该图经过 Web 缩放、JPEG 编解码和颜色转换，不是原始在线 NV12 的逐位对拍，
不能将其置信度与先前全分辨率在线结果直接比较。

## 证据与交接

本机 `records/acceptance/` 与板端 `/home/sunrise/sp_vision_rdk/records/` 保存原始日志、
JSON/JSONL、快照与有限运行返回值；这些运行记录不提交为源码。
帧龄和处理耗时是应用观测值，状态 FPS 是累计结果数除运行时间；
区间 FPS 应由相邻结果计数和采样时间差计算。CPU 以单核 100% 计，多核合计可超过 100%。

精简前仓外完整备份：
`/home/sy/Desktop/rmv/refactor-backups/sp-vpie-before-slim-20261229.tar.gz`。
备份含 434 个普通文件、179426576 字节未压缩内容；精简源码约 20 MB，
统计排除构建目录、日志和实拍记录，保留模型与必要 SDK。

迁移前的来源源码目录没有 `.git`，当时 `git status --short --branch` 返回
`fatal: not a git repository (or any of the parent directories): .git`。
该硬件验收阶段没有可报告的提交 SHA，也没有新建历史或向猜测远端推送。
随后迁入 Aquila-RMVision 时保留了目标仓库的 Git 元数据和历史；此限制仅指来源快照。
后续交接以此设备证据、固定依赖清单和最终二进制哈希区分版本。
