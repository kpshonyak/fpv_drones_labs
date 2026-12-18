"""Перевірка маршруту варіанта 43 на ідеальній карті лабіринту (без симуляції)."""
import pytest

from fpv_course.core.grid import GridMap
from fpv_course.core.inflation import inflate
from fpv_course.core.path_utils import line_is_free
from fpv_course.core.pipeline import PlanningConfig, plan_to_goal
from fpv_course.core.planners import AStarPlanner
from fpv_course.core.route import absolute_targets

from maze_fixture import R01_ADJUSTED_DX, R01_ADJUSTED_DY, maze_grid

ORIGINAL_DX = [4.6, 6.4, 8.2, 6.4, 4.6]
ORIGINAL_DY = [0.8, 1.4, 0.5, -0.4, -1.4]


@pytest.fixture(scope='module')
def grid() -> GridMap:
    return maze_grid()


def fly_route(grid, margin, dx, dy):
    planner = AStarPlanner('diagonal', 8, 1.0)
    cfg = PlanningConfig(safety_margin=margin)
    pos = (0.0, 0.0)
    plans = []
    for goal in absolute_targets(pos, dx, dy):
        plan = plan_to_goal(grid, planner, pos, goal, cfg)
        plans.append(plan)
        if not plan.result.success:
            break
        pos = goal
    return plans


def test_original_r01_points_are_too_close_to_walls(grid):
    plans = fly_route(grid, 0.8, ORIGINAL_DX, ORIGINAL_DY)
    assert not plans[0].result.success
    assert plans[0].result.message == 'goal cell is blocked'


@pytest.mark.parametrize('margin', [0.7, 0.8, 0.9])
def test_adjusted_route_is_feasible_for_all_margins(grid, margin):
    plans = fly_route(grid, margin, R01_ADJUSTED_DX, R01_ADJUSTED_DY)
    assert len(plans) == 5 and all(p.result.success for p in plans)

    blocked = inflate(grid.occupied_mask(), margin - 0.05, grid.resolution)
    for plan in plans[1:]:           # перший відрізок стартує з розширеної зони
        cells = [grid.world_to_cell(*p) for p in plan.waypoints]
        for a, b in zip(cells, cells[1:]):
            assert line_is_free(blocked, a, b)


def test_larger_margin_gives_longer_path_and_fewer_expansions(grid):
    stats = {}
    for m in (0.7, 0.8, 0.9):
        plans = fly_route(grid, m, R01_ADJUSTED_DX, R01_ADJUSTED_DY)
        stats[m] = (sum(p.length for p in plans), sum(p.result.expanded for p in plans))
    assert stats[0.7][0] < stats[0.8][0] < stats[0.9][0]
    assert stats[0.7][1] > stats[0.8][1] > stats[0.9][1]


def test_unknown_cells_can_be_obstacles():
    import numpy as np
    data = np.full((20, 20), -1, dtype=int)
    data[:, 0:3] = 0
    g = GridMap(data, 0.1, 0, 0)
    planner = AStarPlanner()
    goal = (1.5, 0.15)
    assert not plan_to_goal(g, planner, (0.15, 0.15), goal,
                            PlanningConfig(safety_margin=0.0, unknown_as_obstacle=True)).result.success
    ok = plan_to_goal(g, planner, (0.15, 0.15), goal, PlanningConfig(safety_margin=0.0))
    assert ok.result.success and ok.length > 0


def test_goal_outside_partial_map_is_planned_through_unknown(grid):
    # видима зі старту частина лабіринту, як у Cartographer: x -1.3..10.2, y -1.3..7.3
    r0, c0 = grid.world_to_cell(-1.3, -1.3)
    r1, c1 = grid.world_to_cell(10.2, 7.3)
    part = GridMap(grid.data[r0:r1, c0:c1].copy(), grid.resolution,
                   grid.origin_x + c0 * grid.resolution,
                   grid.origin_y + r0 * grid.resolution)
    goal = (-5.1, -0.8)
    assert not part.in_bounds(part.world_to_cell(*goal))
    plan = plan_to_goal(part, AStarPlanner(), (0.0, 0.0), goal, PlanningConfig(safety_margin=0.8))
    assert plan.result.success and plan.waypoints[-1] == goal


def test_goal_slightly_inside_margin_gets_approach_zone():
    import numpy as np
    data = np.zeros((40, 40), dtype=int)
    data[:, 30] = 100                      # стіна x = 3.0..3.1
    g = GridMap(data, 0.1, 0.0, 0.0)
    goal = (2.35, 2.0)                     # 0,65 м до стіни при відступі 0,8 м
    plan = plan_to_goal(g, AStarPlanner(), (0.5, 2.0), goal, PlanningConfig(safety_margin=0.8))
    assert plan.result.success and plan.goal_released
    far = plan_to_goal(g, AStarPlanner(), (0.5, 2.0), (2.75, 2.0),
                       PlanningConfig(safety_margin=0.8))   # 0,25 м - занадто близько
    assert not far.result.success and far.result.message == 'goal cell is blocked'
