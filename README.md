# Aquila RMVision

Aquila 战队 RoboMaster 视觉组的装甲板识别与自瞄研究仓库。

`rmvision_demo` 从图片读取一帧，默认使用传统 OpenCV 装甲板检测器，保存带四点标注的结果。启用 YOLOv5 后也可输出装甲类别编号和模型置信度。Hello World 可用于检查构建环境。

## 当前环境与要求

- CMake 3.20 或更高版本
- 支持 C++20 的编译器（Ubuntu 22.04/24.04 的 GCC/Clang、Windows MSVC 均可）
- Make 或 Ninja（仓库预设默认使用 Unix Makefiles）
- OpenCV 4（core、imgproc、imgcodecs、highgui、videoio 模块）
- 可选的 YOLOv5 后端需要 OpenVINO C++ Runtime 和 OpenCV DNN

## 构建流程

CMake 不直接编译 C++。它先读取 `CMakeLists.txt`，检查编译器并生成构建规则；之后再由 Make 等底层工具完成实际编译。仓库使用“源码目录”和“构建目录”分离的方式，生成文件全部放在 `build/` 下，不会混入 `src/`。

### 第一次构建

在仓库根目录执行：

```bash
# Ubuntu/Debian 示例：安装 OpenCV C++ 开发包
sudo apt install libopencv-dev

cmake --preset debug
cmake --build --preset debug
./build/debug/bin/rmvision_hello

# 在仓库根目录运行图片检测，默认输入 tests/media/2color.png
./build/debug/bin/rmvision_demo
```

上述命令分别表示：

1. `cmake --preset debug`：读取 `CMakePresets.json` 中的 `debug` 配置，检查 C++ 编译器和 OpenCV 4，并在 `build/debug/` 生成构建文件。该配置使用 Debug 模式，并打开编译命令导出。
2. `cmake --build --preset debug`：调用底层构建工具，编译 Hello World、检测器库和图片检测应用，链接 OpenCV。
3. `./build/debug/bin/rmvision_hello`：运行 Hello World，输出 OpenCV 版本和示例矩阵尺寸。
4. `./build/debug/bin/rmvision_demo`：检测 `tests/media/2color.png`，输出检测数量和几何评分，结果保存到 `build/2color_detected.png`。

预设默认使用系统的 Unix Makefiles，因此 Linux 上不需要额外安装 Ninja。Windows 或其他生成器可以通过本机的 `CMakeUserPresets.json` 覆盖，不要修改团队共享的预设。

### 日常增量构建

只修改了 `.cpp` 或 `.h` 文件时，通常直接执行：

```bash
cmake --build --preset debug
./build/debug/bin/rmvision_hello
```

只会重新编译受影响的文件。修改 `CMakeLists.txt` 或 `CMakePresets.json` 后，重新执行配置命令：

```bash
cmake --preset debug
cmake --build --preset debug
```

### Release 构建

Release 版本会启用编译器优化，适合后续做性能测试：

```bash
cmake --preset release
cmake --build --preset release
./build/release/bin/rmvision_hello
```

Debug 和 Release 使用不同的构建目录，可以同时保留。所有构建出的可执行文件都位于对应构建目录的 `bin/` 下，不需要在 `CMakeFiles/` 等中间目录里查找。

### 安装到固定目录

如果希望得到一个更干净、适合交给其他人运行的目录，可以执行：

```bash
cmake --install build/debug --prefix install/debug
./install/debug/bin/rmvision_hello
```

`build/debug/bin/` 是构建产物位置，`install/debug/bin/` 是安装产物位置。后续添加配置文件、模型和运行脚本时，也可以统一放入安装目录，形成一个完整的可运行包。

### 不使用预设的写法

如果暂时不熟悉 CMake Preset，也可以把参数直接写在命令行中：

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Debug
cmake --build build
./build/bin/rmvision_hello
```

其中：

- `-S .` 指定源码目录为当前目录。
- `-B build` 指定构建目录为 `build/`。
- `-DCMAKE_BUILD_TYPE=Debug` 选择 Debug 构建类型。
- `cmake --build build` 执行实际编译。

### 清理并重新构建

通常不需要清理构建目录。如果遇到缓存了旧编译器、旧生成器或旧依赖路径的问题，可以删除对应的构建目录后重新配置：

```bash
python3 -c 'import shutil; shutil.rmtree("build/debug", ignore_errors=True)'
cmake --preset debug
cmake --build --preset debug
```

不要删除源码目录，也不要把 `build/` 提交到 Git。

### 常见问题

- **找不到 C++ 编译器**：安装 GCC/G++ 或 Clang，并重新执行 `cmake --preset debug`。(msvc也行)
- **找不到 OpenCV**：确认已安装 OpenCV 4 的 C++ 开发包；Ubuntu/Debian 可执行 `sudo apt install -y libopencv-dev`，然后重新执行 `cmake --preset debug`。
- **生成器不匹配**：同一个构建目录不能在 Ninja 和 Unix Makefiles 之间直接切换，删除对应的 `build/<配置>/` 后重新配置。
- **程序路径不存在**：先确认 `cmake --build --preset debug` 成功，再运行 `./build/debug/bin/rmvision_hello`。
- **修改后结果没有变化**：确认修改的是当前仓库目录中的文件，并重新执行配置和构建命令。

## 传统装甲板检测器

在仓库根目录执行，输入、输出路径也可以换成绝对路径：

```bash
./build/debug/bin/rmvision_demo tests/media/2color.png build/2color_detected.png

# 仅检测指定颜色；显示窗口是可选的，不加 --show 时无需桌面环境
./build/debug/bin/rmvision_demo tests/media/2color.png build/red_detected.png --color=red
./build/debug/bin/rmvision_demo tests/media/2color.png build/blue_detected.png --color=blue --show
```

`tests/media/2color.png` 的基线结果为 **3 块装甲板：2 红、1 蓝**。图中 `#1/#2/#3` 仅表示本帧输出顺序，四点 `0/1/2/3` 分别表示左上、右上、右下、左下灯条端点。

实现位于 `src/components/detector/`，沿用 `Detector::detect(ImageFrame)` 接口：

1. 灰度亮度阈值与红蓝通道差分共同提取亮灯条，小尺度闭运算连接亮斑。
2. 根据轮廓面积、灯条长宽比和倾角筛选候选。
3. 同色灯条按长度一致性、方向差、中心高度差和归一化间距配对，排除跨过中间灯条的配对。
4. 按几何评分选取配对，每根灯条最多使用一次，输出原图坐标下的四点和包围框。

可调参数集中在 `TraditionalDetectorParams`，由应用创建并传入检测器；默认亮度阈值为 170，红蓝差分阈值为 70，适合当前样例。实际相机的曝光、光照和距离变化后需要重新验证参数。检测组件不执行文件读写、不创建窗口和线程。

`DetectionFrame` 保留输入帧序号和采集时间；`Detection` 增加颜色、大小类型和四点。`target_id=0` 表示数字未知，`confidence` 是几何评分；大小类型也只是按灯条间距比例粗分，尚未接入数字分类器和位姿解算。固定样例不能代表赛场精度，反光和遮挡仍需后续数据验证。

开启并运行离线回归：

```bash
cmake --preset debug -DRMVISION_BUILD_TESTS=ON
cmake --build --preset debug
ctest --test-dir build/debug --output-on-failure
```

回归覆盖实际红蓝图片、颜色筛选、倾斜灯条、大小粗分、共用灯条去重，以及单灯条、异色灯条、白色高亮、角度/长度不匹配、空图和非法输入。窗口显示不参与自动测试。

### 视频离线测试

开启 `RMVISION_BUILD_TESTS` 并构建后，在仓库根目录执行：

```bash
./build/debug/bin/detector_video_test \
  'tests/media/旋转装甲板.mp4' build/video_test/baseline
```

该工具复用检测器默认参数，顺序处理全部帧，无需显示窗口；不属于常规 CTest 回归。输出目录包含：

- `annotated.mp4`：保留输入分辨率和帧率的检测标注视频。
- `summary.txt`：检出帧数、最长连续未检出区间，以及检测调用的平均和 P95 耗时。
- `frames.csv`、`detections.csv`：逐帧计数、耗时，以及每个候选的颜色、类型、几何评分和四点坐标。
- `contact_sheet.jpg`、`first_detected.jpg`、`first_no_detection.jpg`：均匀抽帧预览及代表帧。

当前旋转视频基线：647 帧中 24 帧有检测结果，合计 24 个红色 small 候选，最长连续未检出 246 帧（约 4.10 秒）。抽查第 0 帧可见部分红色亮斑的长宽比约为 1.82 和 1.13，低于当前灯条最小长宽比 2.0；运动模糊会使灯条变宽，现有静态图片参数不能稳定适应该视频。测试没有修改算法或默认参数。

“有检出结果的帧占比”不等于准确率或召回率，后两者需要人工真值标注。耗时仅统计检测调用，不包含解码、绘制和编码；Debug 运行结果也不能直接代表部署性能。重复执行会覆盖同一输出目录的报告，需要比较实验时应使用不同目录。

## 离线 YOLOv5 检测

模型文件直接放在 `models/yolov5.xml` 和 `models/yolov5.bin`。YOLOv5 导出约定为 FP32 `[1, N, 22]`，每个候选包含
8 个角点坐标、目标 logit、4 个颜色分数（蓝、红在前）和 9 个类别分数，占位类别用 IR 元数据
`rmvision/armor_classification=placeholder` 标记。

将 `OpenVINO_DIR` 指向含
`OpenVINOConfig.cmake` 的目录，再开启 YOLOv5。以下以 Linux 路径为例。

```bash
cmake -S . -B build/yolov5 -DCMAKE_BUILD_TYPE=Release -DRMVISION_ENABLE_YOLOV5=ON -DRMVISION_BUILD_TESTS=ON -DOpenVINO_DIR=/path/to/openvino/runtime/cmake
cmake --build build/yolov5

./build/yolov5/bin/rmvision_demo frame.png build/yolov5/detected.png --detector=yolov5 --model=models/yolov5.xml
./build/yolov5/bin/detector_video_test /path/to/sp_vision_25/assets/demo/demo.avi build/yolov5/replay --detector=yolov5 --model=models/yolov5.xml
```

Windows 使用与 OpenCV 和 OpenVINO 匹配的 x64 MSVC 生成器。配置时可传入 `-DOpenCV_DIR=...`，构建时加
`--config Release`，运行 `build/yolov5/bin/Release/` 下的 `.exe`。运行前将 OpenCV 和 OpenVINO 的 DLL 目录加到当前终端的 `PATH`。

两个入口都支持 `--device=CPU` 和 `--color=both`，这也是默认值。YOLO 回放的 `detections.csv` 包含
`target_id`、`confidence` 和原图四点。与原版做同帧对照时，将原版配置的 `use_roi` 和 `use_traditional` 设为 `false`。

## 海康相机实时检测

在 Windows x64 上安装海康 MVS 开发包和运行时。CMake 默认从 `MVCAM_COMMON_RUNENV` 查找开发目录，也可用
`-DMVS_SDK_DIR=...` 指定包含 `Includes` 和 `Libraries/win64` 的 `Development` 目录。
运行前将 MVS、OpenCV 和所用 OpenVINO 的 DLL 目录加到当前终端的 `PATH`。

```powershell
cmake -S . -B build/live -G "Visual Studio 17 2022" -A x64 -DRMVISION_BUILD_TESTS=ON -DRMVISION_ENABLE_HIKROBOT=ON -DRMVISION_ENABLE_YOLOV5=ON -DOpenCV_DIR=C:/path/to/opencv/build -DOpenVINO_DIR=C:/path/to/openvino/runtime/cmake
cmake --build build/live --config Release

.\build\live\bin\Release\camera_detect_test.exe --camera=0 --detector=traditional
.\build\live\bin\Release\camera_detect_test.exe --camera=0 --detector=yolov5 --model=models/yolov5.xml
```

`--camera` 从 0 开始，按 MVS 枚举顺序选择 USB3 Vision 或 GigE Vision 相机。预览期间使用连续采集，画面
标注颜色、四点、分数和已识别的编号。处理 FPS 按预览循环实际处理的帧数计算，检测耗时只统计检测器调用。
按 `Q`、`Esc`、`Ctrl+C` 或关闭窗口退出。相机被其他程序独占时，先结束对该设备的采集。

也可用录像测试同一检测循环。用 `--video=<本地文件>` 选择录像，`--show=false` 可在终端运行并查看帧数和耗时汇总。
`RMVISION_ENABLE_HIKROBOT=OFF` 的构建也可使用录像模式。

```powershell
.\build\live\bin\Release\camera_detect_test.exe --video=C:/path/to/demo.avi --show=false --detector=traditional
.\build\live\bin\Release\camera_detect_test.exe --video=C:/path/to/demo.avi --show=false --detector=yolov5 --model=models/yolov5.xml
```

## 仓库导航

```text
src/                    组件代码和两个可执行入口：Hello World、图片检测应用
models/                 模型元数据约定，不提交模型二进制
data/raw, data/processed/数据说明与后续数据集
docs/research.md        调研资料、技术决策和待确认问题
docs/development-plan.md分阶段开发计划与验收标准
references/             论文、规则、硬件手册索引
```

## 协作约定

每个可审查的改动使用独立分支和小提交；代码格式采用 `.clang-format`，提交前至少完成本地配置、编译和 Hello World 运行。算法、参数和数据集版本必须能追溯；大模型和原始视频不得直接塞进普通 Git 历史。

## 进一步阅读

- [调研报告](docs/research.md)
- [开发计划](docs/development-plan.md)
- [资料索引](references/README.md)
