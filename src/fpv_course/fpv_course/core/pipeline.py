"""Повний цикл планування до однієї цілі: карта -> розширення -> A* -> згладжування.

Цю функцію викликатиме вузол планувальника; вона ж використовується в тестах
на геометрії лабіринту без запуску симуляції.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import List, Optional

import numpy as np

from .grid import GridMap, Point
from .inflation import inflate, release_zone
from .path_utils import count_moves, count_turns, path_length, smooth_path
from .planners import PathPlanner, PlanResult


@dataclass
class PlanningConfig:
    safety_margin: float = 0.8
    occupied_threshold: int = 65
    unknown_as_obstacle: bool = False
    unknown_penalty: float = 2.0        # додаткова вартість входу в невідому клітину
    start_release_radius: float = 0.5   # м, зона вильоту, якщо дрон уже в розширеній зоні
    smoothing: str = 'until_stable'


@dataclass
class PlannedPath:
    result: PlanResult
    waypoints: List[Point] = field(default_factory=list)   # згладжені, у метрах
    length: float = 0.0
    straight_moves: int = 0
    diagonal_moves: int = 0
    turns: int = 0
    smoothing_passes: int = 0


def plan_to_goal(grid: GridMap, planner: PathPlanner, start: Point, goal: Point,
                 cfg: PlanningConfig, extra_obstacles: Optional[np.ndarray] = None) -> PlannedPath:
    occupied = grid.occupied_mask(cfg.occupied_threshold)
    if cfg.unknown_as_obstacle:
        occupied = occupied | grid.unknown_mask()
    if extra_obstacles is not None:
        occupied = occupied | extra_obstacles
    blocked = inflate(occupied, cfg.safety_margin, grid.resolution)

    s = grid.world_to_cell(*start)
    g = grid.world_to_cell(*goal)
    if grid.in_bounds(s) and blocked[s] and cfg.start_release_radius > 0:
        blocked = release_zone(blocked, occupied, s, cfg.start_release_radius, grid.resolution)

    extra = None
    if not cfg.unknown_as_obstacle and cfg.unknown_penalty > 0:
        extra = grid.unknown_mask().astype(float) * cfg.unknown_penalty

    result = planner.plan(blocked, s, g, extra)
    out = PlannedPath(result)
    if not result.success:
        return out

    out.straight_moves, out.diagonal_moves = count_moves(result.path)
    cells, out.smoothing_passes = smooth_path(blocked, result.path, cfg.smoothing)
    pts = [grid.cell_to_world(*c) for c in cells]
    pts[0] = start          # точні старт і ціль замість центрів клітин
    pts[-1] = goal
    out.waypoints = pts
    out.length = path_length(pts)
    out.turns = count_turns(pts)
    return out
