"""Метрики місії (розділ 10, таблиця 7 методички)."""
from __future__ import annotations

import csv
import math
import os
from dataclasses import asdict, dataclass, field
from typing import List, Optional, Sequence

from .grid import Point


def min_valid_range(ranges: Sequence[float], range_min: float, range_max: float) -> Optional[float]:
    """Найменше коректне значення LiDAR (без inf, nan і значень поза межами)."""
    best = None
    for r in ranges:
        if math.isfinite(r) and range_min <= r <= range_max:
            if best is None or r < best:
                best = r
    return best


@dataclass
class MissionMetrics:
    experiment_id: str = ''
    safety_margin: float = 0.0
    planned_length: float = 0.0     # м, сума довжин згладжених шляхів
    flown_distance: float = 0.0     # м
    planning_time: float = 0.0      # с, сумарний
    expanded_cells: int = 0
    straight_moves: int = 0         # у початковому шляху планувальника
    diagonal_moves: int = 0
    turns: int = 0                  # після згладжування
    replans: int = 0
    mission_time: float = 0.0       # с, від зльоту до посадки
    min_obstacle_distance: Optional[float] = None
    max_point_error: Optional[float] = None
    point_errors: List[float] = field(default_factory=list)
    success: bool = False
    failure_reason: str = ''
    # планування всього маршруту на фінальній (повній) карті - для порівняння відступів
    offline_length: Optional[float] = None
    offline_expanded: Optional[int] = None
    offline_planning_time: Optional[float] = None
    _last_position: Optional[Point] = field(default=None, repr=False)

    def add_position(self, p: Point) -> None:
        """Накопичує пройдену відстань за послідовністю положень."""
        if self._last_position is not None:
            self.flown_distance += math.hypot(p[0] - self._last_position[0],
                                              p[1] - self._last_position[1])
        self._last_position = p

    def add_range(self, distance: Optional[float]) -> None:
        if distance is None:
            return
        if self.min_obstacle_distance is None or distance < self.min_obstacle_distance:
            self.min_obstacle_distance = distance

    def add_point_error(self, error: float) -> None:
        self.point_errors.append(error)
        self.max_point_error = max(self.point_errors)

    def as_row(self) -> dict:
        row = {k: v for k, v in asdict(self).items() if not k.startswith('_')}
        row['point_errors'] = ';'.join(f'{e:.3f}' for e in self.point_errors)
        return row

    def append_csv(self, path: str) -> None:
        """Дописує рядок у CSV; заголовок пишеться лише для нового файлу."""
        row = self.as_row()
        new_file = not os.path.exists(path) or os.path.getsize(path) == 0
        with open(path, 'a', newline='', encoding='utf-8') as f:
            writer = csv.DictWriter(f, fieldnames=list(row.keys()))
            if new_file:
                writer.writeheader()
            writer.writerow(row)
