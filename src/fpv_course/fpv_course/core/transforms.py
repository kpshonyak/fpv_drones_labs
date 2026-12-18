"""2D-перетворення між системою одометрії ArduPilot і системою карти."""
from __future__ import annotations

import math
from typing import Tuple

from .grid import Point

Transform2D = Tuple[float, float, float]     # (tx, ty, yaw): з одометрії в карту
IDENTITY: Transform2D = (0.0, 0.0, 0.0)


def yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def apply(tf: Transform2D, p: Point) -> Point:
    tx, ty, yaw = tf
    c, s = math.cos(yaw), math.sin(yaw)
    return c * p[0] - s * p[1] + tx, s * p[0] + c * p[1] + ty


def apply_inverse(tf: Transform2D, p: Point) -> Point:
    tx, ty, yaw = tf
    c, s = math.cos(yaw), math.sin(yaw)
    x, y = p[0] - tx, p[1] - ty
    return c * x + s * y, -s * x + c * y


def compose(a: Transform2D, b: Transform2D) -> Transform2D:
    """a ∘ b: спершу b, потім a."""
    x, y = apply(a, (b[0], b[1]))
    return x, y, a[2] + b[2]


def inverse(a: Transform2D) -> Transform2D:
    x, y = apply_inverse(a, (0.0, 0.0))
    return x, y, -a[2]


def odom_to_map_from_poses(map_base: Transform2D, odom_base: Transform2D) -> Transform2D:
    """Трансформація «одометрія ArduPilot -> карта» через спільне положення дрона.

    map_base - поза дрона на карті (TF map -> base_link від Cartographer),
    odom_base - поза дрона в одометрії ArduPilot (/odometry).
    Cartographer публікує власну систему з назвою odom, тому брати TF map -> odom
    напряму не можна: це інша система, ніж odom в ArduPilot.
    """
    return compose(map_base, inverse(odom_base))
