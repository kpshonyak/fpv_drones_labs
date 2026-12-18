"""Обробка шляху: перевірка прямої видимості, згладжування, підрахунки.

Згладжування (розділ 8.3): точки шляху A* замінюються меншою кількістю
вершин, якщо пряма між ними не перетинає заборонених клітин. Для варіанта
43 режим «до припинення змін»: прохід повторюється, доки шлях змінюється.
"""
from __future__ import annotations

import math
from typing import List, Sequence, Tuple

import numpy as np

from .grid import Cell, Point


def supercover_line(a: Cell, b: Cell) -> List[Cell]:
    """Усі клітини, яких торкається відрізок між центрами клітин a і b.

    Якщо відрізок проходить точно через кут, додаються обидві сусідні
    клітини, тому прохід «крізь кут» перешкоди теж буде помічено.
    """
    r, c = a
    dr, dc = b[0] - a[0], b[1] - a[1]
    nr, nc = abs(dr), abs(dc)
    sr = (dr > 0) - (dr < 0)
    sc = (dc > 0) - (dc < 0)
    cells = [(r, c)]
    ir = ic = 0
    while ir < nr or ic < nc:
        decision = (1 + 2 * ic) * nr - (1 + 2 * ir) * nc
        if decision == 0:           # точно через кут
            cells.append((r, c + sc))
            cells.append((r + sr, c))
            r += sr
            c += sc
            ir += 1
            ic += 1
        elif decision < 0:
            c += sc
            ic += 1
        else:
            r += sr
            ir += 1
        cells.append((r, c))
    return cells


def line_is_free(blocked: np.ndarray, a: Cell, b: Cell) -> bool:
    h, w = blocked.shape
    for r, c in supercover_line(a, b):
        if not (0 <= r < h and 0 <= c < w) or blocked[r, c]:
            return False
    return True


def shortcut_pass(blocked: np.ndarray, path: Sequence[Cell]) -> List[Cell]:
    """Один прохід: з кожної вершини стрибаємо до найдальшої видимої."""
    if len(path) <= 2:
        return list(path)
    result = [path[0]]
    i = 0
    while i < len(path) - 1:
        j = len(path) - 1
        while j > i + 1 and not line_is_free(blocked, path[i], path[j]):
            j -= 1
        result.append(path[j])
        i = j
    return result


def smooth_path(blocked: np.ndarray, path: Sequence[Cell], mode: str = 'until_stable',
                max_iterations: int = 50) -> Tuple[List[Cell], int]:
    """Згладжує шлях. mode: 'off', 'once', 'until_stable'.

    Повертає (новий шлях, кількість виконаних проходів).
    """
    if mode == 'off':
        return list(path), 0
    if mode not in ('once', 'until_stable'):
        raise ValueError(f'unknown smoothing mode: {mode}')
    current = list(path)
    for it in range(1, max_iterations + 1):
        new = shortcut_pass(blocked, current)
        if mode == 'once' or new == current:
            return new, it
        current = new
    return current, max_iterations


def count_moves(path: Sequence[Cell]) -> Tuple[int, int]:
    """(горизонтальні/вертикальні, діагональні) переходи у шляху A*."""
    straight = diagonal = 0
    for a, b in zip(path, path[1:]):
        if a[0] != b[0] and a[1] != b[1]:
            diagonal += 1
        else:
            straight += 1
    return straight, diagonal


def count_turns(points: Sequence[Point], angle_tol_deg: float = 1.0) -> int:
    """Кількість змін напрямку між послідовними сегментами."""
    turns = 0
    for p0, p1, p2 in zip(points, points[1:], points[2:]):
        a1 = math.atan2(p1[1] - p0[1], p1[0] - p0[0])
        a2 = math.atan2(p2[1] - p1[1], p2[0] - p1[0])
        diff = abs((a2 - a1 + math.pi) % (2 * math.pi) - math.pi)
        if math.degrees(diff) > angle_tol_deg:
            turns += 1
    return turns


def path_length(points: Sequence[Point]) -> float:
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(points, points[1:]))
