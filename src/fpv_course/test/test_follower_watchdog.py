import math

import pytest

from fpv_course.core.follower import FollowerConfig, PathFollower
from fpv_course.core.grid import GridMap
from fpv_course.core.pipeline import PlanningConfig, path_is_free
from fpv_course.core.watchdog import DataWatchdog

import numpy as np


def test_follower_limits_speed_and_slows_near_goal():
    f = PathFollower(FollowerConfig(max_speed=0.8, gain=0.5))
    f.set_path([(0, 0), (10, 0)])
    vx, vy = f.command((0, 0))
    assert vx == pytest.approx(0.8) and vy == pytest.approx(0)
    vx, _ = f.command((9.6, 0))
    assert vx == pytest.approx(0.2)                     # 0.5 * 0.4 м
    assert f.command((10, 0)) == (0.0, 0.0)


def test_follower_switches_intermediate_vertices():
    f = PathFollower(FollowerConfig(switch_radius=0.3, min_speed=0.15))
    f.set_path([(0, 0), (1, 0), (1, 5)])
    vx, vy = f.command((0.9, 0.0))                      # вершина (1;0) пройдена
    assert f.index == 2 and vy > 0 and abs(vx) < vy
    assert f.remaining() == [(1, 5)]


def test_follower_min_speed_for_intermediate_vertex():
    f = PathFollower(FollowerConfig(switch_radius=0.1, min_speed=0.15, gain=0.5))
    f.set_path([(0, 0), (0.2, 0), (5, 0)])
    vx, _ = f.command((0.0, 0.0))
    assert vx == pytest.approx(0.15)


def test_follower_without_path_and_config_validation():
    f = PathFollower(FollowerConfig())
    assert not f.has_path and f.command((0, 0)) == (0.0, 0.0)
    f.set_path([(3, 4)])
    assert f.goal == (3, 4)
    vx, vy = f.command((0, 0))
    assert math.hypot(vx, vy) == pytest.approx(0.8)
    with pytest.raises(ValueError):
        FollowerConfig(max_speed=0)
    with pytest.raises(ValueError):
        FollowerConfig(max_speed=0.5, min_speed=0.6)


def test_watchdog():
    w = DataWatchdog(['odom', 'scan'], timeout=1.0)
    assert w.stale(0.0) == ['odom', 'scan']
    w.update('odom', 0.0)
    w.update('scan', 0.5)
    assert w.all_fresh(1.0)
    assert w.stale(1.2) == ['odom']
    with pytest.raises(KeyError):
        w.update('map', 0.0)
    with pytest.raises(ValueError):
        DataWatchdog(['a'], 0)


def test_path_is_free_detects_new_obstacle_but_ignores_small_changes():
    data = np.zeros((60, 60), dtype=int)
    grid = GridMap(data, 0.1, 0.0, 0.0)
    cfg = PlanningConfig(safety_margin=0.8)
    path = [(5.0, 3.0)]
    assert path_is_free(grid, cfg, (1.0, 3.0), path)

    near = data.copy()
    near[39, 20:30] = 100                    # стіна на 0,85 м від прямої y=3,0
    assert path_is_free(GridMap(near, 0.1, 0, 0), cfg, (1.0, 3.0), path)

    blocked = data.copy()
    blocked[25:35, 30] = 100                 # перешкода прямо на шляху
    assert not path_is_free(GridMap(blocked, 0.1, 0, 0), cfg, (1.0, 3.0), path)
