"""Ідеальна карта лабіринту з maze.sdf (ardupilot_gz_gazebo/worlds) для тестів.

Кожна стіна: (pose_x, pose_y, yaw_deg, зміщення центру вздовж стіни, довжина).
Товщина стін 0,2 м. Значення взято з файлу maze.sdf.
"""
import math

import numpy as np

from fpv_course.core.grid import GridMap

WALLS = [(-10, -10, 90, 10, 20), (-10, -10, 0, 10, 20), (10, -10, 90, 8.5, 17),
         (-10, 10, 0, 10, 20), (-7, -7, 0, 8.5, 17), (-7, -7, 90, 7, 14),
         (-4, -4, 0, 7, 14), (-4, -4, 90, 4, 8), (-1, -1, 0, 5.5, 11),
         (-1, -1, 90, 4, 8), (-4, 7, 90, 1.5, 3), (-1, 4, 0, 1, 2),
         (2, 7, 0, 4, 8), (5, 2, 90, 2.5, 5)]
THICKNESS = 0.2


def maze_grid(resolution: float = 0.05) -> GridMap:
    origin = -10.5
    n = int(round(21.0 / resolution))
    data = np.zeros((n, n), dtype=np.int16)
    for px, py, yaw, off, length in WALLS:
        c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
        cx, cy = px + off * c, py + off * s
        hx, hy = (length / 2, THICKNESS / 2) if abs(c) > 0.5 else (THICKNESS / 2, length / 2)
        c0 = int(math.floor((cx - hx - origin) / resolution))
        c1 = int(math.ceil((cx + hx - origin) / resolution))
        r0 = int(math.floor((cy - hy - origin) / resolution))
        r1 = int(math.ceil((cy + hy - origin) / resolution))
        data[r0:r1, c0:c1] = 100
    return GridMap(data, resolution, origin, origin)


# Маршрут R01 після корекції точок (див. пояснювальну записку): (dx, dy), м
R01_ADJUSTED_DX = [5.1, 5.9, 8.2, 5.9, 5.1]
R01_ADJUSTED_DY = [0.8, 1.4, 0.5, -0.4, -1.4]
