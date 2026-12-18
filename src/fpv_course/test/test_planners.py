import math

import numpy as np
import pytest

from fpv_course.core.planners import AStarPlanner, diagonal, euclidean, manhattan, zero

SQRT2 = math.sqrt(2)


def empty(n=10):
    return np.zeros((n, n), bool)


def test_straight_line_cost():
    res = AStarPlanner().plan(empty(), (0, 0), (0, 5))
    assert res.success and res.cost == pytest.approx(5)
    assert res.path[0] == (0, 0) and res.path[-1] == (0, 5)


def test_diagonal_move_costs_sqrt2():
    res = AStarPlanner().plan(empty(), (0, 0), (3, 3))
    assert res.cost == pytest.approx(3 * SQRT2) and len(res.path) == 4


def test_four_connected_has_no_diagonals():
    res = AStarPlanner('manhattan', connectivity=4).plan(empty(), (0, 0), (3, 3))
    assert res.cost == pytest.approx(6)
    for a, b in zip(res.path, res.path[1:]):
        assert abs(a[0] - b[0]) + abs(a[1] - b[1]) == 1


def test_no_corner_cutting():
    grid = empty(3)
    grid[0, 1] = True
    grid[1, 0] = True          # дві зайняті клітини по діагоналі
    res = AStarPlanner().plan(grid, (0, 0), (1, 1))
    assert not res.success


def test_no_corner_cutting_single_obstacle():
    grid = empty(3)
    grid[0, 1] = True
    res = AStarPlanner().plan(grid, (0, 0), (1, 1))
    assert res.success and res.cost == pytest.approx(2)   # обхід, а не діагональ


def test_path_around_wall():
    grid = empty(7)
    grid[1:7, 3] = True
    res = AStarPlanner().plan(grid, (6, 0), (6, 6))
    assert res.success
    assert all(not grid[c] for c in res.path)
    for a, b in zip(res.path, res.path[1:]):
        assert max(abs(a[0] - b[0]), abs(a[1] - b[1])) == 1


def test_no_path_and_blocked_endpoints():
    grid = empty(5)
    grid[:, 2] = True
    p = AStarPlanner()
    assert p.plan(grid, (0, 0), (0, 4)).message == 'no path'
    assert p.plan(grid, (0, 2), (0, 4)).message == 'start cell is blocked'
    assert p.plan(grid, (0, 0), (0, 2)).message == 'goal cell is blocked'
    assert p.plan(grid, (0, 0), (9, 9)).message == 'start or goal outside the map'


def test_start_equals_goal():
    res = AStarPlanner().plan(empty(), (2, 2), (2, 2))
    assert res.success and res.path == [(2, 2)] and res.cost == 0 and res.expanded == 1


def test_heuristics_values():
    assert manhattan((0, 0), (3, 4)) == 7
    assert euclidean((0, 0), (3, 4)) == 5
    assert diagonal((0, 0), (3, 4)) == pytest.approx(3 * SQRT2 + 1)
    assert zero((0, 0), (3, 4)) == 0


def test_astar_matches_dijkstra_cost_and_expands_less():
    rng = np.random.default_rng(43)
    for _ in range(20):
        grid = rng.random((30, 30)) < 0.25
        grid[0, 0] = grid[29, 29] = False
        a = AStarPlanner('diagonal').plan(grid, (0, 0), (29, 29))
        d = AStarPlanner('zero').plan(grid, (0, 0), (29, 29))
        assert a.success == d.success
        if a.success:
            assert a.cost == pytest.approx(d.cost)     # евристика допустима
            assert a.expanded <= d.expanded


def test_weighted_astar_expands_not_more():
    grid = empty(40)
    grid[5:35, 20] = True
    a = AStarPlanner(weight=1.0).plan(grid, (20, 0), (20, 39))
    w = AStarPlanner(weight=2.0).plan(grid, (20, 0), (20, 39))
    assert w.success and w.expanded <= a.expanded and w.cost >= a.cost - 1e-9


def test_extra_cost_changes_route():
    grid = empty(5)
    penalty = np.zeros((5, 5))
    penalty[0:4, 2] = 10.0                     # дорога "невідома" смуга
    res = AStarPlanner().plan(grid, (0, 0), (0, 4), penalty)
    assert (4, 2) in res.path


@pytest.mark.parametrize('kwargs', [dict(heuristic='bad'), dict(connectivity=6), dict(weight=0.5)])
def test_invalid_parameters(kwargs):
    with pytest.raises(ValueError):
        AStarPlanner(**kwargs)
