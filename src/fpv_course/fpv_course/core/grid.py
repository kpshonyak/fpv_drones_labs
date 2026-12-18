"""Карта зайнятості та перетворення координат «світ <-> клітина».

Модуль не залежить від ROS 2: його можна тестувати без симуляції (NFR-11).
Формат даних такий самий, як у nav_msgs/msg/OccupancyGrid:
масив розміром height x width, рядки йдуть по осі y, стовпці - по осі x;
0..100 - імовірність зайнятості у відсотках, -1 - невідома клітина.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Sequence, Tuple

import numpy as np

Cell = Tuple[int, int]          # (row, col)
Point = Tuple[float, float]     # (x, y) у метрах

UNKNOWN = -1


@dataclass
class GridMap:
    """Карта зайнятості з прив'язкою до світових координат."""

    data: np.ndarray            # int, форма (height, width)
    resolution: float           # розмір клітини, м
    origin_x: float             # світова координата лівого нижнього кута, м
    origin_y: float

    def __post_init__(self) -> None:
        self.data = np.asarray(self.data, dtype=np.int16)
        if self.data.ndim != 2:
            raise ValueError('data must be a 2D array')
        if self.resolution <= 0:
            raise ValueError('resolution must be positive')

    @classmethod
    def from_flat(cls, flat: Sequence[int], width: int, height: int,
                  resolution: float, origin_x: float, origin_y: float) -> 'GridMap':
        """Створює карту з одновимірного масиву, як у OccupancyGrid.data."""
        if len(flat) != width * height:
            raise ValueError(f'expected {width * height} cells, got {len(flat)}')
        data = np.asarray(flat, dtype=np.int16).reshape(height, width)
        return cls(data, resolution, origin_x, origin_y)

    @property
    def height(self) -> int:
        return self.data.shape[0]

    @property
    def width(self) -> int:
        return self.data.shape[1]

    def world_to_cell(self, x: float, y: float) -> Cell:
        """Формули (5)-(6) методички: col = floor((x - origin_x) / res)."""
        col = math.floor((x - self.origin_x) / self.resolution)
        row = math.floor((y - self.origin_y) / self.resolution)
        return row, col

    def cell_to_world(self, row: int, col: int) -> Point:
        """Повертає координати центру клітини."""
        x = self.origin_x + (col + 0.5) * self.resolution
        y = self.origin_y + (row + 0.5) * self.resolution
        return x, y

    def in_bounds(self, cell: Cell) -> bool:
        row, col = cell
        return 0 <= row < self.height and 0 <= col < self.width

    def occupied_mask(self, occupied_threshold: int = 65) -> np.ndarray:
        """Клітини, імовірність зайнятості яких не менша за поріг."""
        return self.data >= occupied_threshold

    def unknown_mask(self) -> np.ndarray:
        return self.data == UNKNOWN
