import numpy as np
import pytest

from fpv_course.core.path_utils import (count_moves, count_turns, line_is_free, path_length,
                                        shortcut_pass, smooth_path, supercover_line)
from fpv_course.core.planners import AStarPlanner


def test_supercover_straight_and_symmetric_endpoints():
    assert supercover_line((0, 0), (0, 3)) == [(0, 0), (0, 1), (0, 2), (0, 3)]
    line = supercover_line((0, 0), (2, 5))
    assert line[0] == (0, 0) and line[-1] == (2, 5)
    for a, b in zip(line, line[1:]):
        assert abs(a[0] - b[0]) + abs(a[1] - b[1]) <= 2


def test_supercover_includes_both_cells_at_corner():
    line = supercover_line((0, 0), (1, 1))
    assert (0, 1) in line and (1, 0) in line


def test_line_is_free():
    grid = np.zeros((5, 5), bool)
    assert line_is_free(grid, (0, 0), (4, 4))
    grid[2, 2] = True
    assert not line_is_free(grid, (0, 0), (4, 4))
    assert not line_is_free(grid, (0, 0), (0, 9))        # за межами карти


def test_smoothing_on_empty_map_gives_two_points():
    grid = np.zeros((20, 20), bool)
    path = AStarPlanner().plan(grid, (0, 0), (15, 7)).path
    smooth, passes = smooth_path(grid, path)
    assert smooth == [(0, 0), (15, 7)] and passes >= 1


def test_smoothing_keeps_path_collision_free():
    grid = np.zeros((20, 20), bool)
    grid[0:15, 10] = True
    path = AStarPlanner().plan(grid, (0, 0), (0, 19)).path
    smooth, _ = smooth_path(grid, path)
    assert smooth[0] == path[0] and smooth[-1] == path[-1]
    assert len(smooth) < len(path)
    for a, b in zip(smooth, smooth[1:]):
        assert line_is_free(grid, a, b)


def test_smoothing_modes():
    grid = np.zeros((10, 10), bool)
    path = [(0, 0), (0, 1), (1, 2), (2, 3)]
    assert smooth_path(grid, path, 'off') == (path, 0)
    once, n = smooth_path(grid, path, 'once')
    assert n == 1 and once == shortcut_pass(grid, path)
    with pytest.raises(ValueError):
        smooth_path(grid, path, 'bad')


def test_short_paths_unchanged():
    grid = np.zeros((3, 3), bool)
    assert shortcut_pass(grid, [(0, 0), (1, 1)]) == [(0, 0), (1, 1)]


def test_until_stable_respects_iteration_limit():
    grid = np.zeros((10, 10), bool)
    path = [(0, 0), (0, 1), (0, 2), (1, 3)]
    smooth, n = smooth_path(grid, path, 'until_stable', max_iterations=1)
    assert n == 1


def test_count_moves():
    assert count_moves([(0, 0), (0, 1), (1, 2), (2, 2)]) == (2, 1)


def test_count_turns_and_length():
    pts = [(0, 0), (1, 0), (2, 0), (2, 1), (3, 2)]
    assert count_turns(pts) == 2
    assert path_length([(0, 0), (3, 4), (3, 6)]) == pytest.approx(7)
