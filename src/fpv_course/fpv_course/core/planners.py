"""Планувальники шляху на сітці.

Варіант 43 (алгоритм B): A*, діагональна евристика, 8 сусідів, вага h = 1,0.
Інші режими (Dijkstra, манхеттенська/евклідова евристика, Weighted A*)
задаються параметрами того самого класу, тож алгоритм можна замінити
без змін у решті системи (NFR-8).
"""
from __future__ import annotations

import heapq
import math
import time
from abc import ABC, abstractmethod
from dataclasses import dataclass, field
from typing import Callable, Dict, List, Optional

import numpy as np

from .grid import Cell

SQRT2 = math.sqrt(2.0)

NEIGHBORS_4 = [(-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0)]
NEIGHBORS_8 = NEIGHBORS_4 + [(-1, -1, SQRT2), (-1, 1, SQRT2),
                             (1, -1, SQRT2), (1, 1, SQRT2)]


# --- евристики: оцінка відстані між клітинами a і b у клітинах ---------------
def manhattan(a: Cell, b: Cell) -> float:
    return abs(a[0] - b[0]) + abs(a[1] - b[1])


def euclidean(a: Cell, b: Cell) -> float:
    return math.hypot(a[0] - b[0], a[1] - b[1])


def diagonal(a: Cell, b: Cell) -> float:
    """Діагональна (октильна) відстань: точна довжина шляху на порожній 8-сітці."""
    dr, dc = abs(a[0] - b[0]), abs(a[1] - b[1])
    return (dr + dc) + (SQRT2 - 2.0) * min(dr, dc)


def zero(a: Cell, b: Cell) -> float:
    """h(n) = 0 - алгоритм Dijkstra."""
    return 0.0


HEURISTICS: Dict[str, Callable[[Cell, Cell], float]] = {
    'manhattan': manhattan,
    'euclidean': euclidean,
    'diagonal': diagonal,
    'zero': zero,
}


@dataclass
class PlanResult:
    """Результат планування (поля потрібні для метрик розділу 10)."""

    success: bool
    path: List[Cell] = field(default_factory=list)
    cost: float = 0.0               # довжина шляху в клітинах
    expanded: int = 0               # кількість розгорнутих клітин
    planning_time: float = 0.0      # с
    message: str = ''


class PathPlanner(ABC):
    """Спільний інтерфейс планувальника."""

    @abstractmethod
    def plan(self, blocked: np.ndarray, start: Cell, goal: Cell,
             extra_cost: Optional[np.ndarray] = None) -> PlanResult:
        """blocked - маска заборонених клітин; extra_cost - додаткова вартість входу."""


class AStarPlanner(PathPlanner):
    def __init__(self, heuristic: str = 'diagonal', connectivity: int = 8,
                 weight: float = 1.0) -> None:
        if heuristic not in HEURISTICS:
            raise ValueError(f'unknown heuristic: {heuristic}')
        if connectivity not in (4, 8):
            raise ValueError('connectivity must be 4 or 8')
        if weight < 1.0:
            raise ValueError('weight must be >= 1.0')
        self.heuristic = HEURISTICS[heuristic]
        self.neighbors = NEIGHBORS_8 if connectivity == 8 else NEIGHBORS_4
        self.weight = weight

    def plan(self, blocked: np.ndarray, start: Cell, goal: Cell,
             extra_cost: Optional[np.ndarray] = None) -> PlanResult:
        t0 = time.perf_counter()
        h, w = blocked.shape

        def inside(c: Cell) -> bool:
            return 0 <= c[0] < h and 0 <= c[1] < w

        def done(ok: bool, msg: str, path=None, cost=0.0, expanded=0) -> PlanResult:
            return PlanResult(ok, path or [], cost, expanded,
                              time.perf_counter() - t0, msg)

        if not inside(start) or not inside(goal):
            return done(False, 'start or goal outside the map')
        if blocked[start]:
            return done(False, 'start cell is blocked')
        if blocked[goal]:
            return done(False, 'goal cell is blocked')

        g_score = {start: 0.0}
        parent: Dict[Cell, Cell] = {}
        closed = np.zeros_like(blocked, dtype=bool)
        counter = 0                 # для стабільного порядку при рівних f
        heap = [(self.weight * self.heuristic(start, goal), counter, start)]
        expanded = 0

        while heap:
            _, _, cur = heapq.heappop(heap)
            if closed[cur]:
                continue
            closed[cur] = True
            expanded += 1
            if cur == goal:
                path = [cur]
                while cur in parent:
                    cur = parent[cur]
                    path.append(cur)
                path.reverse()
                return done(True, 'ok', path, g_score[goal], expanded)

            for dr, dc, step in self.neighbors:
                nxt = (cur[0] + dr, cur[1] + dc)
                if not inside(nxt) or blocked[nxt] or closed[nxt]:
                    continue
                # заборона діагоналі крізь кут перешкоди: обидві сусідні
                # ортогональні клітини мають бути вільні
                if dr and dc and (blocked[cur[0] + dr, cur[1]]
                                  or blocked[cur[0], cur[1] + dc]):
                    continue
                cost = g_score[cur] + step
                if extra_cost is not None:
                    cost += float(extra_cost[nxt])
                if cost < g_score.get(nxt, math.inf):
                    g_score[nxt] = cost
                    parent[nxt] = cur
                    counter += 1
                    f = cost + self.weight * self.heuristic(nxt, goal)
                    heapq.heappush(heap, (f, counter, nxt))

        return done(False, 'no path', expanded=expanded)
