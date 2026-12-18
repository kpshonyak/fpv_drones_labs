"""Маршрут із контрольних точок і контроль їх досягнення."""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List, Optional, Sequence

from .grid import Point


def absolute_targets(start: Point, dx: Sequence[float], dy: Sequence[float]) -> List[Point]:
    """Формули (3)-(4) методички: x = x0 - dx, y = y0 - dy."""
    if len(dx) != len(dy):
        raise ValueError('dx and dy must have the same length')
    if len(dx) < 4:
        raise ValueError('route must contain at least 4 waypoints (FR-4)')
    return [(start[0] - a, start[1] - b) for a, b in zip(dx, dy)]


def point_error(actual: Point, target: Point) -> float:
    """Формула (8): евклідова відстань між фактичною і заданою точкою."""
    return math.hypot(actual[0] - target[0], actual[1] - target[1])


@dataclass
class WaypointResult:
    index: int
    target: Point
    actual: Point
    error: float


class RouteProgress:
    """Відстежує, яка контрольна точка поточна, і фіксує їх досягнення."""

    def __init__(self, targets: Sequence[Point], tolerance: float = 0.20) -> None:
        if tolerance <= 0:
            raise ValueError('tolerance must be positive')
        self.targets = list(targets)
        self.tolerance = tolerance
        self.index = 0
        self.results: List[WaypointResult] = []

    @property
    def finished(self) -> bool:
        return self.index >= len(self.targets)

    @property
    def current(self) -> Optional[Point]:
        return None if self.finished else self.targets[self.index]

    def distance_to_current(self, position: Point) -> float:
        target = self.current
        return math.inf if target is None else point_error(position, target)

    def is_reached(self, position: Point) -> bool:
        target = self.current
        return target is not None and point_error(position, target) <= self.tolerance

    def mark_reached(self, position: Point) -> WaypointResult:
        """Фіксує результат поточної точки й переходить до наступної."""
        if self.finished:
            raise RuntimeError('route already finished')
        target = self.targets[self.index]
        res = WaypointResult(self.index, target, position, point_error(position, target))
        self.results.append(res)
        self.index += 1
        return res
