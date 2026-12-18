"""Розширення перешкод на безпечний відступ (розділ 8.2 методички).

Клітина вважається забороненою, якщо відстань від її центру до центру
будь-якої зайнятої клітини не перевищує безпечного відступу.
"""
from __future__ import annotations

import math
from typing import List, Tuple

import numpy as np

from .grid import Cell


def disk_offsets(radius_m: float, resolution: float) -> List[Tuple[int, int]]:
    """Зміщення (dr, dc) усіх клітин у колі радіусом radius_m."""
    if radius_m < 0:
        raise ValueError('radius must be non-negative')
    r = int(math.floor(radius_m / resolution))
    limit = (radius_m / resolution) ** 2 + 1e-9
    return [(dr, dc)
            for dr in range(-r, r + 1)
            for dc in range(-r, r + 1)
            if dr * dr + dc * dc <= limit]


def inflate(occupied: np.ndarray, margin_m: float, resolution: float) -> np.ndarray:
    """Повертає маску заборонених клітин: зайняті клітини, розширені на margin_m."""
    occupied = np.asarray(occupied, dtype=bool)
    blocked = occupied.copy()
    h, w = occupied.shape
    rows, cols = np.nonzero(occupied)
    if rows.size == 0:
        return blocked
    for dr, dc in disk_offsets(margin_m, resolution):
        r = rows + dr
        c = cols + dc
        ok = (r >= 0) & (r < h) & (c >= 0) & (c < w)
        blocked[r[ok], c[ok]] = True
    return blocked


def release_zone(blocked: np.ndarray, occupied: np.ndarray, center: Cell,
                 radius_m: float, resolution: float) -> np.ndarray:
    """Дозволяє рух у зоні навколо center, крім справді зайнятих клітин.

    Потрібно, коли дрон уже стоїть у розширеній зоні (наприклад, старт
    лише за 0,95 м від стін при відступі 0,9 м): без цього планувальник
    одразу повідомив би, що шляху немає. Повертає нову маску.
    """
    result = np.array(blocked, dtype=bool, copy=True)
    h, w = result.shape
    r0, c0 = center
    for dr, dc in disk_offsets(radius_m, resolution):
        r, c = r0 + dr, c0 + dc
        if 0 <= r < h and 0 <= c < w and not occupied[r, c]:
            result[r, c] = False
    return result
