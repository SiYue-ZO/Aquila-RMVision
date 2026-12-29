# RDK X5 交叉构建与部署

> 状态: 现役 | 适用平台: x86 开发机 → RDK X5 | 依据: commit f3971e4（迁入的精简链路；实测证据注明来源快照） | 最后核对: 2026-12-29

生产代码在开发机交叉编译，X5 运行海康 SDK、BPU 与 Web。
本次板卡为 aarch64、Ubuntu 22.04.5、glibc 2.35、约 6.9 GiB RAM。
这些是本次设备事实，不保证所有 X5 镜像相同；板端 apt/镜像更新后重新同步 sysroot。

## 开发机与 SSH

需要 CMake、Ninja、rsync、Python3、binutils、pkg-config，可选 ccache。
host 核心测试还需 OpenCV core/imgproc/imgcodecs/calib3d、Eigen3、fmt、spdlog、yaml-cpp、
nlohmann-json 开发包，不需要 ROS、Ceres、OpenVINO、BPU 或 MVS SDK。

```bash
ssh sunrise@192.168.6.109
```

不要在命令行、仓库或文档写密码。脚本的非交互认证可配置 SSH key/agent 或本机 SSH 别名；
相机探针和视觉程序均不需要为了识别设备而向仓库放凭据。
本次 IP 是局域网地址；地址变化时通过 `RDK_HOST` 覆盖。
使用本机 SSH 别名时显式设置，例如 `RDK_HOST=rdk scripts/sync-sysroot.sh`。

## 准备交叉工具链

已确认本机镜像 `openexplorer/ai_toolchain_ubuntu_20_x5_cpu:v1.2.8` 包含：
`/opt/arm-gnu-toolchain-11.3.rel1-x86_64-aarch64-none-linux-gnu`。
可提取到用户目录，不把工具链复制进源码仓：

```bash
mkdir -p "$HOME/toolchains"
sp_tc_container="$(docker create openexplorer/ai_toolchain_ubuntu_20_x5_cpu:v1.2.8)"
docker cp "$sp_tc_container:/opt/arm-gnu-toolchain-11.3.rel1-x86_64-aarch64-none-linux-gnu" "$HOME/toolchains/"
docker rm "$sp_tc_container"
```

没有镜像时，可从 [Arm GNU Toolchain](https://developer.arm.com/downloads/-/arm-gnu-toolchain-downloads)
取得同一 `11.3.rel1` 的 x86_64→aarch64-none-linux-gnu 包，核对官方校验后解压。
使用其它工具链时显式设 `SP_RDK_TOOLCHAIN_PREFIX` 为其 bin 目录，并通过 ABI 门禁核验，
不能把宿主 Ubuntu 的 glibc 当目标 ABI。

## 海康与 sysroot

先在板端准备相同版本的完整 MVS ARM64 运行时，保留厂商头、库、传输层、版本和许可。
工程 vendor 目录为 `third_party/hikrobot/`。只复制 `libMvCameraControl.so` 可能仍缺 USB3
运行期加载库；需在板端通过探针验证。BPU 开发头和运行时由 X5 系统包提供。

```bash
RDK_HOST=sunrise@192.168.6.109 scripts/sync-sysroot.sh
```

默认 sysroot 在 `~/sysroots/rdk-x5`，可用 `SP_RDK_SYSROOT` 覆盖。
同步头文件、目标库和必要 CMake 配置，保留符号链接，不同步设备节点或目标可执行工具。
脚本更新 `platform/rdk/sysroot.manifest`，记录 ABI 上限和同步时间。
`platform/rdk/sysroot_packages.txt` 是本次人工采集的相关包版本快照，不由同步脚本刷新；
换板或升级后应重新采集，不能拿旧板包清单替代当前设备。

工具链文件负责 aarch64、目标 sysroot、Debian multiarch 搜索、宿主工具选择和相对 RPATH。
`CMAKE_FIND_ROOT_PATH` 只管 CMake 查找，不能替代链接器使用的 `CMAKE_SYSROOT`。
不要把宿主 OpenCV、SDK 或 pkg-config 结果混入目标构建。

## 编译与门禁

```bash
cmake --preset host-tests
cmake --build --preset host-tests
ctest --preset host-tests
SP_JOBS=8 scripts/rdk-build.sh
```

生产配置只生成 `standard_rdk`、海康探针、离线 BPU 检查和三个核心标定程序；需要单独目标时，
使用 `scripts/rdk-build.sh standard_rdk` 等。所有准备部署的 ELF 都要跑门禁，
不能只检查主程序。

门禁验证：架构为 aarch64；所需 GLIBC/GLIBCXX/CXXABI 不超目标；
目标依赖可解析；运行时搜索路径不含开发机绝对路径。
关键 manifest/sysroot 缺失必须失败。厂商 SDK 的 `dlopen` 依赖还需运行探针，
这部分不能由 `readelf DT_NEEDED` 单独证明。

## 部署与运行

```bash
RDK_HOST=sunrise@192.168.6.109 \
RDK_PROJECT_DIR=/home/sunrise/sp_vision_rdk \
scripts/rdk-deploy.sh
```

部署应包含本轮产物、单设备配置、模型、海康完整运行时、脚本与必要文档。
现场标定后的配置是板端权威，日常同步不能悄悄覆盖；首次部署与显式覆盖按脚本选项处理。
当前脚本首次传缺失配置，已有文件默认保留；明确要覆盖时才加 `--with-configs`。
模型校验值见[相机与模型](../../reference/camera_and_model.md)。

板端先执行 `camera_probe`，再按[运行调试手册](run_and_debug.md)启动。
直接执行 `build/` 内的程序时先设置 MVS 的运行期搜索目录：

```bash
export LD_LIBRARY_PATH="$PWD/third_party/hikrobot/lib/arm64${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
```

`scripts/run.sh` 已设置该变量。首次相机权限执行 `scripts/setup-camera-permissions.sh`，
用户需属于 `video` 组；脚本以 sudo 安装限于海康 VID/PID 的 udev 规则，主程序本身以普通用户运行。
运行位置保持在工程根目录，产物位于一级 `build/`，使 `$ORIGIN` 相对 SDK 路径成立。
首次板端验收保留完整错误和版本信息；不通过时不靠放宽门禁或 CPU 推理回退掩盖。

## 常见故障

| 症状 | 检查 |
|---|---|
| 找不到 OpenCV/fmt 等目标包 | sysroot 是否同步完整，multiarch CMake 搜索是否命中目标目录 |
| `Exec format error` | 是否传了 host-tests 产物或在编译阶段执行目标工具 |
| GLIBC/GLIBCXX 超版本 | 工具链、sysroot 与目标镜像是否匹配，不能仅换一个软链接 |
| 海康库能链接、相机仍无法枚举 | SDK 运行期传输层、库目录、USB 权限和设备占用 |
| 主程序能起但没有 BPU | 生产构建必须要求 SDK 和模型，不能保留“编掉推理”的降级路径 |
| 板端参数与开发机不同 | 检查部署保护策略，先导出板端配置再决定覆盖，勿抹掉现场标定 |
