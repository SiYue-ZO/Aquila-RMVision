# 海康 6 mm 内参与手眼标定

> 状态: 现役 | 适用平台: RDK X5，解算可离线 | 依据: commit f3971e4（迁入的精简链路；实测证据注明来源快照） | 最后核对: 2026-12-29

标定工具固定为 `capture`、`calibrate_camera`、`calibrate_handeye`。
没有 Web 标定服务或第二套相机配置。更换相机、镜头、对焦、尺寸、ROI、CFA 或翻转后，
原结果都需重新核验；不能从名义 6 mm 焦距反算一组参数冒充实测。

本页直接运行二进制前，先在板端工程根目录设置海康运行期库路径，并按
[运行手册](run_and_debug.md)安装相机 udev 规则、确认用户属于 `video` 组；标定不需要 root 运行：

```bash
export LD_LIBRARY_PATH="$PWD/third_party/hikrobot/lib/arm64${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
```

## 口径与标定板

`configs/auto_aim.yaml` 是设备与标定结果的唯一来源。
`configs/calibration_board.yaml` 只描述板型、内角点行列数、间距及采集条件，
没有相机 SN、曝光、ROI 或翻转的副本。
棋盘格 `pattern_cols/rows` 是**内角点数**；`center_distance_mm` 为相邻角点间距，单位 mm。
按手头实体板修改，不把随仓示例的 8×6、25 mm 当成所有标定板的规格。

停止主程序，先验证实际取帧信息：

```bash
./build/camera_probe configs/auto_aim.yaml --frames 30 --timeout 15
```

建议标定前固定 SN 和图像几何，保持相机与镜头安装和对焦不变。
采集与生产必须使用同一口径。采集文件会记录实际 SN、宽高、CFA、曝光和时间来源。

## 无头内参采集

```bash
./build/capture configs/auto_aim.yaml \
  --board configs/calibration_board.yaml \
  --output records/calibration/session01 --frames 30 --timeout 180
```

输出目录必须为空。采集只使用相机，不打开 MCU、不生成虚假姿态文件。
将板移到中心、四角、不同距离和倾角，满足检测、时间间隔及角点位移后自动保存。
程序要求完成指定张数，超时或相机错误会以失败退出，不能把残缺采集记为完成。

输出为连续编号 PNG、逐帧 YAML，以及 `camera.yaml` 采集口径/标定板元数据。
不要手动混入其它尺寸图像、删除中间编号或复制另一相机的 metadata。

```bash
./build/calibrate_camera records/calibration/session01 \
  configs/auto_aim.yaml configs/calibration_board.yaml \
  > records/calibration/session01/intrinsics_candidate.yaml
```

该命令只打印候选，不改运行配置。程序检查至少六张可用图、连续编号、统一尺寸、
采集口径与板参数一致、有限正焦距和图内主点，并拒绝 RMS 重投影误差 ≥1 px。
当前 OpenCV 标定固定 `k3=0`。

检查候选 `camera_matrix/distort_coeffs`、有效图像数和重投影误差，再用未参与求解的图像
与已知距离独立验证。误差小不自动代表视野覆盖、角度方向或尺寸单位正确。
手动审核后更新运行配置的两组内参数值，并从候选的 `calibration` 段复制实际口径指纹：
`camera_sn/width/height/bayer/flip/offset_x/offset_y`。保留候选与采集元数据，
`calibration.enabled` 仍设为 false，暂不启用完整标定。
只有通过独立图像、尺寸和采集口径复核后，才将 `calibration.intrinsics_validated` 从默认
false 设为 true；手眼求解器依赖这个明确状态，不能用单位矩阵或只看重投影数值绕过。

## 手眼边界与离线解算

本轮 MCU 没有实时姿态接口，因此 `capture --handeye` 明确拒绝执行。
只有未来获得与每张图对应的真实、有效、带时间依据的云台姿态，才可完成现场手眼采集。
none/replay、全零四元数和凭空单位四元数都不能用来制造“实测手眼成功”。

离线求解器仍保留：同名编号 `.txt` 里写 `w x y z`，与真实采集图逐张对应：

```bash
./build/calibrate_handeye records/calibration/handeye01 \
  configs/auto_aim.yaml configs/calibration_board.yaml \
  > records/calibration/handeye01/extrinsics_candidate.yaml
```

先把已验证内参及对应的完整口径指纹写入运行配置，并标记 `calibration.intrinsics_validated: true`；
该标记不代表外参完成，`calibration.enabled` 仍保持 false。
手眼求解拒绝缺姿态、非有限/不近单位的四元数、混合尺寸、
可用配对少于六组，以及只绕单轴、缺少至少两个旋转方向的样本。
候选 `t_camera2gimbal` 最终单位 m；旋转须为合法正交矩阵。
当前求解使用云台旋转中心不平移的假设，安装与坐标约定见[坐标文档](../../design/coordinates.md)。

## 完整启用与复核

真实内参、外参和 IMU 安装旋转都验证后，才设置 `calibration.enabled: true`，
并复核内参阶段已填写的相机 SN、实际 width/height、Bayer 名称、flip 与 offset_x/offset_y。
运行时会核对指纹、矩阵形状/有限性、旋转正交性以及内参主点。
任一失败继续只检测和预览，不用错误三维参数继续规划。

至少复核：目标在图像中心时的视轴方向、已知距离、三轴转动后的世界目标稳定性、
普通/平衡/前哨板重投影，以及实际安装平移是否合理。
默认未标定配置中的单位矩阵不能通过人工改 enabled 变成有效实测标定。
