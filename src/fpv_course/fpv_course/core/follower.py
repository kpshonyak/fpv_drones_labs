"""Виконавець шляху: перетворює положення дрона на команду швидкості (розділ 8.3).

Основа - пропорційне керування з лабораторної роботи 2:
    v = min(max_speed, gain * відстань),
але ціллю є не одна точка, а по черзі вершини згладженого шляху A*.
Біля кожної вершини швидкість зменшується (FR-7), проміжні вершини
перемикаються на відстані switch_radius, остання - контрольна точка.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List, Sequence, Tuple

from .grid import Point


@dataclass
class FollowerConfig:
    max_speed: float = 0.8      # м/с, базова гранична швидкість варіанта
    gain: float = 0.5           # 1/с
    min_speed: float = 0.15     # м/с, щоб не «завмирати» перед проміжною вершиною
    switch_radius: float = 0.15  # м, коли перемикатися на наступну вершину

    def __post_init__(self) -> None:
        if not 0.0 < self.max_speed:
            raise ValueError('max_speed must be positive')
        if self.min_speed > self.max_speed:
            raise ValueError('min_speed must not exceed max_speed')


class PathFollower:
    def __init__(self, cfg: FollowerConfig) -> None:
        self.cfg = cfg
        self.path: List[Point] = []
        self.index = 0

    def set_path(self, waypoints: Sequence[Point]) -> None:
        """Новий шлях; перша вершина - точка, з якої планували, тому стартуємо з 1."""
        self.path = list(waypoints)
        self.index = 1 if len(self.path) > 1 else 0

    @property
    def has_path(self) -> bool:
        return bool(self.path)

    @property
    def goal(self) -> Point:
        return self.path[-1]

    def remaining(self) -> List[Point]:
        """Вершини, які ще треба пройти (для перевірки на оновленій карті)."""
        return self.path[self.index:]

    def command(self, position: Point) -> Tuple[float, float]:
        """Повертає (vx, vy) у системі одометрії."""
        if not self.path:
            return 0.0, 0.0
        last = len(self.path) - 1
        while self.index < last and _dist(position, self.path[self.index]) <= self.cfg.switch_radius:
            self.index += 1
        target = self.path[self.index]
        dx, dy = target[0] - position[0], target[1] - position[1]
        d = math.hypot(dx, dy)
        if d < 1e-6:
            return 0.0, 0.0
        speed = min(self.cfg.max_speed, self.cfg.gain * d)
        if self.index < last:
            speed = max(speed, self.cfg.min_speed)
        return speed * dx / d, speed * dy / d


def _dist(a: Point, b: Point) -> float:
    return math.hypot(a[0] - b[0], a[1] - b[1])
