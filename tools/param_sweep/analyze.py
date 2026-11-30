#!/usr/bin/env python3
"""读取参数扫描 CSV，生成 Markdown 数据表格。

设计原则：表格从原始 CSV 自动生成，不手工抄数字。
手工转录是实验报告最常见的错误来源，自动化能保证报告与数据一致。
"""

from __future__ import annotations

import argparse
import csv
from collections import defaultdict
from pathlib import Path


def load_rows(csv_path: Path) -> list[dict[str, str]]:
    with csv_path.open(newline="", encoding="utf-8") as handle:
        return list(csv.DictReader(handle))


def build_table(rows: list[dict[str, str]], mode: str) -> str:
    """按 (模糊核, 阈值) 透视检出数量，生成 Markdown 表格。"""
    filtered = [row for row in rows if row["mode"] == mode]
    if not filtered:
        return f"（没有 {mode} 模式的数据）"

    kernels = sorted({int(row["kernel_size"]) for row in filtered})
    ratios = sorted({float(row["min_aspect_ratio"]) for row in filtered})
    lookup = {
        (int(row["kernel_size"]), float(row["min_aspect_ratio"])): row
        for row in filtered
    }

    header = "| 核大小 \\ 阈值 | " + " | ".join(f"{ratio:.1f}" for ratio in ratios) + " |\n"
    header += "| --- | " + " | ".join("---" for _ in ratios) + " |"
    lines = [header]
    for kernel in kernels:
        cells = []
        for ratio in ratios:
            row = lookup.get((kernel, ratio))
            if row is None:
                cells.append("-")
            else:
                red = int(row["red_count"])
                blue = int(row["blue_count"])
                cells.append(f"R{red}/B{blue}")
        lines.append(f"| {kernel} | " + " | ".join(cells) + " |")
    return "\n".join(lines)


def build_summary(rows: list[dict[str, str]]) -> str:
    """统计每个模式、每个阈值下的总检出帧次（满分 = 核数 × 2 块装甲板）。"""
    kernels = sorted({int(row["kernel_size"]) for row in rows})
    max_total = len(kernels) * 2
    stats: dict[tuple[str, float], int] = defaultdict(int)
    for row in rows:
        key = (row["mode"], float(row["min_aspect_ratio"]))
        stats[key] += int(row["red_count"]) + int(row["blue_count"])

    lines = ["| 模式 | 阈值 | 检出数 | 满分 | 检出率 |", "| --- | --- | --- | --- | --- |"]
    for mode in ("physical", "geometric"):
        for ratio in sorted({float(row["min_aspect_ratio"]) for row in rows}):
            total = stats[(mode, ratio)]
            lines.append(
                f"| {mode} | {ratio:.1f} | {total} | {max_total} | "
                f"{100.0 * total / max_total:.1f}% |"
            )
    return "\n".join(lines)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="分析参数扫描结果并输出 Markdown 表格")
    parser.add_argument("--input", required=True, help="sweep.cpp 输出的 CSV 路径")
    parser.add_argument("--output", required=True, help="Markdown 输出路径")
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    csv_path = Path(args.input)
    output_path = Path(args.output)

    rows = load_rows(csv_path)
    if not rows:
        raise SystemExit("CSV 没有数据行")

    content = "\n\n".join(
        [
            "## 原始数据透视\n",
            "### physical 模式（真实运动模糊：亮度、颜色差分、长宽比同时变化）\n",
            build_table(rows, "physical"),
            "\n### geometric 模式（几何等价拉宽：仅长宽比变化）\n",
            build_table(rows, "geometric"),
            "\n### 各阈值总体检出率\n",
            build_summary(rows),
        ]
    )
    output_path.parent.mkdir(parents=True, exist_ok=True)
    output_path.write_text(content, encoding="utf-8")
    print(f"分析完成：{len(rows)} 行数据 -> {output_path}")


if __name__ == "__main__":
    main()
