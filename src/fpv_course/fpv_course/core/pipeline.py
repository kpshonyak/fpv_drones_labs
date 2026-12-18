"""Повний цикл планування до однієї цілі: карта -> розширення -> A* -> згладжування.

Цю функцію викликатиме вузол планувальника; вона ж використовується в тестах
на геометрії лабіринту без запуску симуляції.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import List, Optional, Sequence

from .grid import GridMap, Point
from .inflation import disk_offsets, inflate, release_zone
from .path_utils import count_moves, count_turns, line_is_free, path_length, smooth_path
from .planners import PathPlanner, PlanResult


@dataclass
class PlanningConfig:
    safety_margin: float = 0.8
    occupied_threshold: int = 65
    unknown_as_obstacle: bool = False
    unknown_penalty: float = 0.3        # додаткова вартість входу в невідому клітину
    start_release_radius: float = 0.5   # м, зона вильоту, якщо дрон уже в розширеній зоні
    goal_release_radius: float = 0.3    # м, зона підльоту, якщо ціль на реальній карті ближче за відступ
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
    goal_released: bool = False         # ціль лежала в розширеній зоні, відкрито зону підльоту


def build_blocked(grid: GridMap, cfg: PlanningConfig, margin: Optional[float] = None,
                  release_at: Optional[Point] = None):
    """Повертає (зайняті клітини, заборонені клітини) для заданого відступу.

    Якщо release_at задано і дрон стоїть у розширеній зоні, навколо нього
    відкривається зона вильоту радіусом cfg.start_release_radius.
    """
    occupied = grid.occupied_mask(cfg.occupied_threshold)
    if cfg.unknown_as_obstacle:
        occupied = occupied | grid.unknown_mask()
    blocked = inflate(occupied, cfg.safety_margin if margin is None else margin,
                      grid.resolution)
    if release_at is not None and cfg.start_release_radius > 0:
        cell = grid.world_to_cell(*release_at)
        if grid.in_bounds(cell) and blocked[cell]:
            blocked = release_zone(blocked, occupied, cell,
                                   cfg.start_release_radius, grid.resolution)
    return occupied, blocked


def _touches_free(blocked, cell, radius_m: float, resolution: float) -> bool:
    """Чи є вільна (не заборонена) клітина в колі навколо cell."""
    h, w = blocked.shape
    for dr, dc in disk_offsets(radius_m, resolution):
        r, c = cell[0] + dr, cell[1] + dc
        if 0 <= r < h and 0 <= c < w and not blocked[r, c]:
            return True
    return False


def plan_to_goal(grid: GridMap, planner: PathPlanner, start: Point, goal: Point,
                 cfg: PlanningConfig) -> PlannedPath:
    """Будує згладжений шлях від start до goal (обидві точки в системі карти)."""
    grid = grid.expanded_to_include([start, goal])
    occupied, blocked = build_blocked(grid, cfg, release_at=start)
    s = grid.world_to_cell(*start)
    g = grid.world_to_cell(*goal)
    goal_released = False
    if (grid.in_bounds(g) and blocked[g] and not occupied[g]
            and cfg.goal_release_radius > 0):
        # зона підльоту має сенс, лише якщо в її межах є вільні клітини,
        # тобто ціль лише трохи заходить у розширену зону
        released = release_zone(blocked, occupied, g, cfg.goal_release_radius, grid.resolution)
        if (released != blocked).any() and _touches_free(blocked, g, cfg.goal_release_radius,
                                                          grid.resolution):
            blocked = released
            goal_released = True

    extra = None
    if not cfg.unknown_as_obstacle and cfg.unknown_penalty > 0:
        extra = grid.unknown_mask().astype(float) * cfg.unknown_penalty

    result = planner.plan(blocked, s, g, extra)
    out = PlannedPath(result, goal_released=goal_released)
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


def path_is_free(grid: GridMap, cfg: PlanningConfig, position: Point,
                 waypoints: Sequence[Point], tolerance: float = 0.15) -> bool:
    """Чи лишився шлях від position через waypoints вільним на оновленій карті.

    Перевірка ведеться з відступом (safety_margin - tolerance): дрібні зміни
    карти біля межі відступу не повинні викликати постійних перебудов,
    а нова перешкода на шляху - повинна.
    """
    margin = max(0.0, cfg.safety_margin - tolerance)
    grid = grid.expanded_to_include([position] + list(waypoints))
    _, blocked = build_blocked(grid, cfg, margin=margin, release_at=position)
    pts = [position] + list(waypoints)
    cells = [grid.world_to_cell(*p) for p in pts]
    return all(line_is_free(blocked, a, b) for a, b in zip(cells, cells[1:]))
