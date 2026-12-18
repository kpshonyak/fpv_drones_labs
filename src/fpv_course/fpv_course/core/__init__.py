"""Алгоритмічне ядро без залежності від ROS 2 (тестується окремо, NFR-11)."""
from .grid import GridMap
from .inflation import inflate, release_zone
from .planners import AStarPlanner, PathPlanner, PlanResult
from .path_utils import count_moves, count_turns, line_is_free, path_length, smooth_path
from .route import RouteProgress, absolute_targets, point_error
from .metrics import MissionMetrics, min_valid_range

__all__ = [
    'GridMap', 'inflate', 'release_zone', 'AStarPlanner', 'PathPlanner', 'PlanResult',
    'count_moves', 'count_turns', 'line_is_free', 'path_length', 'smooth_path',
    'RouteProgress', 'absolute_targets', 'point_error', 'MissionMetrics', 'min_valid_range',
]
