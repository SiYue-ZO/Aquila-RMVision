#!/usr/bin/env bash
# 独立编译参数扫描工具，不修改仓库的 CMakeLists.txt。
#
# 为什么独立编译：
#   实验工具是一次性研究脚本，不是仓库的长期构件。
#   把它塞进主构建会让所有成员都被迫编译实验代码，不符合"职责隔离"原则。
#   想长期保留时，再决定是否并入 CMake。
#
# 用法：在 MSYS2 MinGW64 环境中执行：
#   bash tools/param_sweep/build_sweep.sh
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/../.." && pwd)"
OUTPUT_DIR="${REPO_ROOT}/build/param_sweep"
mkdir -p "${OUTPUT_DIR}"

echo "=== 编译 param_sweep ==="
echo "仓库根目录: ${REPO_ROOT}"
echo "输出目录:   ${OUTPUT_DIR}"

# 本机 MSYS2 提供 OpenCV 5（pkg-config 名为 opencv5）。
# 若环境是 OpenCV 4，把下面的 opencv5 改成 opencv4 即可，代码本身兼容两个版本。
OPENCV_PC=opencv5
if pkg-config --exists opencv4; then
  OPENCV_PC=opencv4
fi

echo "使用 pkg-config 包: ${OPENCV_PC}"

# OpenCV 5 把 contourArea/minAreaRect/boundingRect 从 imgproc.hpp 移到了
# geometry/2d.hpp，导致仓库检测器（按 OpenCV 4 编写）编译失败。
# 用 -include 在编译期注入该头文件，既不修改仓库源码，又能让实验继续。
# 注意：这只是实验环境的兼容手段，不代表仓库已支持 OpenCV 5。
EXTRA_INCLUDES=""
if pkg-config --modversion "${OPENCV_PC}" | grep -q '^5\.'; then
  EXTRA_INCLUDES="-include opencv2/geometry/2d.hpp"
  echo "检测到 OpenCV 5，注入兼容头文件"
fi

g++ -std=c++20 -O2 -Wall -Wextra -Wpedantic ${EXTRA_INCLUDES} \
  -I"${REPO_ROOT}/src" \
  $(pkg-config --cflags "${OPENCV_PC}") \
  "${SCRIPT_DIR}/sweep.cpp" \
  "${REPO_ROOT}/src/components/detector/detector.cpp" \
  $(pkg-config --libs "${OPENCV_PC}") \
  -o "${OUTPUT_DIR}/param_sweep.exe"

echo "编译完成: ${OUTPUT_DIR}/param_sweep.exe"
