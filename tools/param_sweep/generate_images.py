#!/usr/bin/env python3
"""生成参数扫描实验用的合成装甲板图像。

设计思路（这是本实验最关键的一步）：
  仓库 README 怀疑"运动模糊让灯条变宽、长宽比下降，低于默认阈值 2.0，
  所以旋转视频漏检"。但真实视频里模糊程度、光照、距离同时变化，
  无法单独证明是长宽比导致的。

  合成图把其他因素全部固定（亮度、颜色、尺寸、位置），
  只让"模糊强度"变化，这样检出与否就能唯一归因到长宽比这一项。

生成的图像放在 build/param_sweep/images/，不会提交到 Git。
"""

from __future__ import annotations

import argparse
from pathlib import Path

import cv2
import numpy as np

# 画布尺寸与灯条参数：与 tests/detector_test.cpp 的合成图保持同一量级。
IMAGE_WIDTH = 640
IMAGE_HEIGHT = 480
LIGHT_WIDTH = 10  # 灯条像素宽度（未模糊时）
LIGHT_LENGTH = 70  # 灯条像素长度（未模糊时）
PAIR_GAP = 120  # 两根灯条中心间距，用于构造一对装甲板

# BGR 颜色。检测器要求同时满足：
#   1) 灰度亮度 > brightness_threshold（默认 170）
#   2) 通道差分 > color_difference_threshold（默认 70）
# 蓝色若用 (255,200,0)，灰度约 145 < 170，会被亮度门槛挡掉。
# 改用 (255,255,0) 青色亮芯：灰度 = 0.114*255 + 0.587*255 ≈ 179 > 170，
# 且 B-R = 255 > 70。这也符合真实过曝蓝色灯条呈青白色的现象。
RED = (0, 255, 255)
BLUE = (255, 255, 0)

# 红色装甲板放在画面中部；蓝色装甲板放在下方，用于验证颜色筛选不受影响。
RED_CENTER = (IMAGE_WIDTH // 2 - PAIR_GAP // 2, IMAGE_HEIGHT // 2)
BLUE_CENTER = (IMAGE_WIDTH // 2 - PAIR_GAP // 2, IMAGE_HEIGHT // 2 + 140)


def draw_light(image: np.ndarray, center: tuple[int, int], length: int, width: int,
               color: tuple[int, int, int]) -> None:
    """画一根竖直灯条。参数与 C++ 测试里的 drawLight 语义一致。"""
    cx, cy = center
    top_left = (cx - width // 2, cy - length // 2)
    bottom_right = (cx + width // 2 + width % 2, cy + length // 2 + length % 2)
    cv2.rectangle(image, top_left, bottom_right, color, thickness=cv2.FILLED)


def draw_armor(image: np.ndarray, left_center: tuple[int, int], color: tuple[int, int, int]) -> None:
    """画一对灯条，构成一块装甲板。左右灯条间距即 PAIR_GAP。"""
    draw_light(image, left_center, LIGHT_LENGTH, LIGHT_WIDTH, color)
    draw_light(image, (left_center[0] + PAIR_GAP, left_center[1]),
               LIGHT_LENGTH, LIGHT_WIDTH, color)


def motion_blur(image: np.ndarray, kernel_size: int) -> np.ndarray:
    """水平方向运动模糊：核越大，灯条被拉得越宽，长宽比越小。

    这是模拟"相机与目标相对横向运动"的最简单模型。真实运动模糊
    还包含加速度、抖动和曝光时间，这里刻意只保留单一变量。
    """
    if kernel_size <= 1:
        return image.copy()
    kernel = np.zeros((kernel_size, kernel_size), dtype=np.float32)
    kernel[kernel_size // 2, :] = 1.0 / kernel_size
    return cv2.filter2D(image, ddepth=-1, kernel=kernel, borderType=cv2.BORDER_CONSTANT)


def draw_armor_blurred(image: np.ndarray, left_center: tuple[int, int],
                       color: tuple[int, int, int], kernel_size: int) -> None:
    """先把灯条拉宽到模糊后的宽度，再用原亮度填充。

    关键设计：直接对图像做运动模糊会同时降低亮度和颜色差分，
    那样检测器会先被 brightness_threshold 和 color_difference_threshold 挡住，
    无法单独研究长宽比的影响。这里用"几何等价"的画法——
    把灯条宽度设为 原宽度 + (kernel_size - 1)，但保持颜色不变，
    得到的长宽比与真实运动模糊一致，同时亮度和颜色差分恒定。
    """
    blurred_width = LIGHT_WIDTH + (kernel_size - 1)
    draw_light(image, left_center, LIGHT_LENGTH, blurred_width, color)
    draw_light(image, (left_center[0] + PAIR_GAP, left_center[1]),
               LIGHT_LENGTH, blurred_width, color)


def make_sample(kernel_size: int, mode: str) -> np.ndarray:
    """生成一张样本：一块红色装甲板 + 一块蓝色装甲板。

    mode = "physical": 真实运动模糊，亮度/颜色差分/长宽比同时变化。
                       更接近真实场景，但多个变量混杂，不能单独归因。
    mode = "geometric": 几何等价拉宽，只让长宽比变化，亮度与颜色差分恒定。
                        用于隔离变量，确认长宽比本身是否是瓶颈。
    """
    image = np.zeros((IMAGE_HEIGHT, IMAGE_WIDTH, 3), dtype=np.uint8)
    if mode == "physical":
        draw_armor(image, RED_CENTER, RED)
        draw_armor(image, BLUE_CENTER, BLUE)
        return motion_blur(image, kernel_size)
    if mode == "geometric":
        draw_armor_blurred(image, RED_CENTER, RED, kernel_size)
        draw_armor_blurred(image, BLUE_CENTER, BLUE, kernel_size)
        return image
    raise ValueError(f"Unknown mode: {mode}")


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="生成参数扫描用的合成图集")
    parser.add_argument("--output", required=True, help="输出目录（建议 build/param_sweep/images）")
    parser.add_argument(
        "--kernels",
        default="1,3,5,7,9,11,13,15,17,19",
        help="运动模糊核大小列表，逗号分隔；必须为奇数",
    )
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    output = Path(args.output)
    output.mkdir(parents=True, exist_ok=True)

    kernels = [int(value.strip()) for value in args.kernels.split(",") if value.strip()]
    for kernel_size in kernels:
        if kernel_size < 1 or kernel_size % 2 == 0:
            raise ValueError(f"模糊核必须是正奇数，收到 {kernel_size}")

        for mode in ("physical", "geometric"):
            image = make_sample(kernel_size, mode)
            path = output / f"{mode}_{kernel_size:02d}.png"
            if not cv2.imwrite(str(path), image):
                raise RuntimeError(f"无法写入图像: {path}")
            print(f"已生成 {path.name}  kernel={kernel_size}")

    print(f"\n共生成 {len(kernels) * 2} 张图像到 {output}")
    print("下一步：用 C++ 检测器逐张跑检测，统计不同参数下的检出情况。")


if __name__ == "__main__":
    main()
