# 海康相机与现役 BPU 模型

> 状态: 现役 | 适用平台: RDK X5 | 依据: commit f3971e4（迁入的精简链路；实测证据注明来源快照） | 最后核对: 2026-12-29

## 硬件与 SDK

相机为海康 MV-CS016-10UC，镜头为海康官方 6 mm，与
[同济上游硬件说明](https://github.com/TongjiSuperPower/sp_vision_25/blob/bd9f5e798fa3c6dd3b483ae6627796afb41c608d/readme.md#L48)
一致。板端 `lsusb` 已识别到该型号；分辨率、SN、实际像素类型、曝光和帧率以
`camera_probe` 的运行结果为准，不使用另一台相机的旧配置值。

2026-12-29 板端探针已实际打开并取帧，得到以下口径：

| 项目 | 本次实测 |
|---|---|
| MVS 报告版本 | 3.2.0.3 |
| 相机 SN | DA5116210 |
| 图像 | 1440×1080，RAW8，RGGB |
| 曝光 | 5000 μs（5 ms） |
| 时间戳 | `host_receive`；设备 ticks 有记录但尚未映射到主机时间 |

这些值只对应本次相机与配置。更换设备或修改采集口径后重新跑探针，不将表中数值强加给驱动。

海康 MVS ARM64 SDK 不只包含 `libMvCameraControl.so`。USB3 传输层和图像处理库可能
由 SDK 运行期加载，不一定出现在 ELF `DT_NEEDED` 列表。部署完整版本的运行时、依赖和
许可说明后，必须实测枚举、打开与连续取帧。不能将仅能链接视为 SDK 已完整安装。
MVS 来源为[海康官方支持页](https://www.hikrobotics.com/cn2/service/support/)，
记录实际安装版本，不把下载链接可访问等同于安装成功。
本轮官方包下载受 HTTP 403 限制，实际补齐的 SDK 来源固定在
`third_party/hikrobot/manifest.json`：`chenjunnn/ros2_hik_camera` 的 `hikSDK` 子树，
commit `ebe1f1a934efc0b1fcb75758c0a34fdb56dcd0f3`，运行报告版本 3.2.0.3。
这只是固定来源的 SDK 文件，不引入 ROS 运行依赖；许可与文件哈希随 vendor 清单保留。

`io::Camera` 是唯一生产相机后端。配置 `camera.sn` 为空时只允许唯一 USB 目标相机；
多设备必须显式指定 SN，不按枚举顺序猜。驱动显式请求 RAW8 并报告实际格式，
支持 RGGB/BGGR/GRBG/GBRG 的明确布局映射；ROI 奇偶偏移与翻转会改变 CFA。
相机线程只复制 RAW 并归还 SDK buffer，BGR 转换仅供标定调用者使用。

主机接收时间使用 `steady_clock`，来源标为 `host_receive`。
设备 tick、SDK 自带主机时间和该时间不属于可直接相减的同一时钟域。
当前没有经过实测的曝光时刻映射，不宣称已经完成相机/IMU 硬同步。

## 现役权重

| 项目 | 规格 |
|---|---|
| 文件 | `assets/szu2026_infantry_B_splitout_nv12.bin` |
| SHA256 | `d19a820aab67e8cd306cac26ca5afde45c4da165f34dd1cd0fd0bde7a8d4fff0` |
| 运行后端 | 地平线 hbDNN / RDK X5 BPU |
| 网络输入 | NV12，宽 640、高 480 |
| 输出 | 3 个 F32 张量：颜色 4 通道、类别 9 通道、关键点 8 通道，各 6300 候选 |
| 来源依据 | 本仓已有 SZU2026 量化产物；原解码记录引用 SZURPVision/26_NNDeployment_Lib_and_Detection_Models commit ccb5dfe0 |

本轮不训练、不重新量化、不下载其它模型。启动时校验现用张量规格，
无法识别的权重不能静默进入另一套解码。模型与上游权重的许可应随资产来源记录保留；
没有明确授权时，不扩大对外再分发范围。
现役权重经本次明确要求随 Git 提交，克隆即可取得；其它模型导出仍默认忽略。
`assets/manifest.json` 保存模型清单，`scripts/check-assets.py` 同时验证模型与
`third_party/hikrobot/manifest.json` 列出的 SDK 文件哈希；运行期传输层是否齐全仍以板端探针为准。

相机图像按实际宽高计算 letterbox 比例与 padding，模型的固定尺寸不代表相机必须输出
640×480。关键点先从网络图还原为源图坐标，再进行精修和 PnP。
四点统一顺序为左上、右上、右下、左下。

## 解码与颜色处理

SZU 输出已经是概率和网络图绝对关键点坐标，不重复添加 sigmoid 或栅格偏移。
类别置信度来自九类别最大值，没有独立 objectness；颜色通道为蓝、红、白、紫。
角点排列必须按现役解码置换为 Solver 所需点序。

当前保留颜色聚合、可信度/margin 门限、CV 灯条判色和历史滞回：

1. 单一 NMS anchor 会随模糊/运动切换，框内多 anchor 聚合减少颜色抖动。
2. 门限使用通道最大证据，不能擅自改成会稀释强证据的框内均值。
3. CV 在两侧灯条条带统计 HSV，排除数字面板、削顶和低饱和像素；可靠时覆盖网络颜色，
   UNKNOWN 时回到网络流程。红蓝票差不足时不能强判。
4. 历史框按 IoU 关联，换色经过连续帧确认；已知目标的低可信单帧与新目标区别处理。

现役阈值不是海康新环境下精度保证。用实拍红蓝样本检查白平衡、曝光、削顶和运动模糊，
再记录所用 SDK、采集口径与模型哈希。调颜色之前先核对 CFA 和 NV12 UV 顺序。
关闭的 CPU 数字复核与 OpenVINO 权重已经退出生产链。
