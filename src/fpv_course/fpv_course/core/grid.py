"""Карта зайнятості та перетворення координат «світ <-> клітина».

Модуль не залежить від ROS 2: його можна тестувати без симуляції (NFR-11).
Формат даних такий самий, як у nav_msgs/msg/OccupancyGrid:
масив розміром height x width, рядки йдуть по осі y, стовпці - по осі x;
0..100 - імовірність зайнятості у відсотках, -1 - невідома клітина.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Iterable, Sequence, Tuple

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

    def expanded_to_include(self, points: Iterable[Point], padding: float = 3.0) -> 'GridMap':
        """Нова карта, доповнена невідомими клітинами навколо карти й точок.

        Cartographer будує карту лише видимої частини лабіринту, а контрольна
        точка може лежати за стіною, якої лідар ще не бачив. Поле padding
        навколо дає планувальнику місце, щоб обійти ще не побачені стіни.
        """
        pts = list(points)
        res = self.resolution
        map_x1 = self.origin_x + self.width * res
        map_y1 = self.origin_y + self.height * res
        x_min = min([p[0] for p in pts] + [self.origin_x]) - padding
        y_min = min([p[1] for p in pts] + [self.origin_y]) - padding
        x_max = max([p[0] for p in pts] + [map_x1]) + padding
        y_max = max([p[1] for p in pts] + [map_y1]) + padding
        left = max(0, math.ceil((self.origin_x - x_min) / res - 1e-9))
        bottom = max(0, math.ceil((self.origin_y - y_min) / res - 1e-9))
        right = max(0, math.ceil((x_max - map_x1) / res - 1e-9))
        top = max(0, math.ceil((y_max - map_y1) / res - 1e-9))
        if not (left or bottom or right or top):
            return self
        data = np.full((self.height + bottom + top, self.width + left + right),
                       UNKNOWN, dtype=np.int16)
        data[bottom:bottom + self.height, left:left + self.width] = self.data
        return GridMap(data, res, self.origin_x - left * res, self.origin_y - bottom * res)
