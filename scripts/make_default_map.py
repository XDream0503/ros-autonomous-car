#!/usr/bin/env python3
"""生成与 worlds/hangar.sdf 对应的参考占用栅格地图。

这张图只是为了让 navigation.launch.py 开箱可跑，真实精度不如自己用 SLAM 建的图。
换了场地之后请用 map_saver 保存自己的地图并替换。

    python3 scripts/make_default_map.py
"""

from __future__ import annotations

import math
import os

RESOLUTION = 0.05
ORIGIN_X = 0.0
ORIGIN_Y = -5.0
WIDTH_M = 12.0
HEIGHT_M = 10.0

FREE = 254
OCCUPIED = 0
UNKNOWN = 205

WIDTH = int(round(WIDTH_M / RESOLUTION))
HEIGHT = int(round(HEIGHT_M / RESOLUTION))

PILLARS = [(4.0, 2.5, 0.25), (4.0, -2.5, 0.25), (8.5, 0.0, 0.30)]
PANELS = [(6.0, 4.6, 2.0, 0.1), (6.0, -4.6, 2.0, 0.1)]


def world_to_cell(x: float, y: float) -> tuple:
    col = int((x - ORIGIN_X) / RESOLUTION)
    row = HEIGHT - 1 - int((y - ORIGIN_Y) / RESOLUTION)
    return row, col


def main() -> None:
    grid = [[FREE for _ in range(WIDTH)] for _ in range(HEIGHT)]

    border = 2
    for row in range(HEIGHT):
        for col in range(WIDTH):
            if (
                row < border
                or row >= HEIGHT - border
                or col < border
                or col >= WIDTH - border
            ):
                grid[row][col] = OCCUPIED

    for px, py, radius in PILLARS:
        r_cells = radius / RESOLUTION
        cx = (px - ORIGIN_X) / RESOLUTION
        cy = HEIGHT - 1 - (py - ORIGIN_Y) / RESOLUTION
        for row in range(max(0, int(cy - r_cells) - 1), min(HEIGHT, int(cy + r_cells) + 2)):
            for col in range(max(0, int(cx - r_cells) - 1), min(WIDTH, int(cx + r_cells) + 2)):
                if math.hypot(col - cx, row - cy) <= r_cells + 0.5:
                    grid[row][col] = OCCUPIED

    for px, py, length, thickness in PANELS:
        half_l = length / 2.0
        half_t = thickness / 2.0
        r0, c0 = world_to_cell(px - half_l, py + half_t)
        r1, c1 = world_to_cell(px + half_l, py - half_t)
        for row in range(min(r0, r1), max(r0, r1) + 1):
            for col in range(min(c0, c1), max(c0, c1) + 1):
                if 0 <= row < HEIGHT and 0 <= col < WIDTH:
                    grid[row][col] = OCCUPIED

    out_dir = os.path.join(
        os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
        "src",
        "inspection_bringup",
        "maps",
    )
    os.makedirs(out_dir, exist_ok=True)

    pgm_path = os.path.join(out_dir, "hangar.pgm")
    with open(pgm_path, "wb") as handle:
        handle.write(f"P5\n{WIDTH} {HEIGHT}\n255\n".encode("ascii"))
        for row in grid:
            handle.write(bytes(row))

    yaml_path = os.path.join(out_dir, "hangar.yaml")
    with open(yaml_path, "w", encoding="utf-8") as handle:
        handle.write(
            "# 由 scripts/make_default_map.py 生成，与 worlds/hangar.sdf 对应\n"
            "image: hangar.pgm\n"
            f"resolution: {RESOLUTION}\n"
            f"origin: [{ORIGIN_X}, {ORIGIN_Y}, 0.0]\n"
            "negate: 0\n"
            "occupied_thresh: 0.65\n"
            "free_thresh: 0.196\n"
        )

    print(f"已生成 {pgm_path} ({WIDTH}x{HEIGHT})")
    print(f"已生成 {yaml_path}")


if __name__ == "__main__":
    main()
