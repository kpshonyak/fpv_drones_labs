import math

import pytest

from fpv_course.core.metrics import MissionMetrics, min_valid_range
from fpv_course.core.route import RouteProgress, absolute_targets, point_error


def test_absolute_targets_use_minus_sign():
    t = absolute_targets((1.0, 2.0), [4.6, 6.4, 8.2, 6.4], [0.8, 1.4, 0.5, -0.4])
    assert t[0] == pytest.approx((-3.6, 1.2))
    assert t[3] == pytest.approx((-5.4, 2.4))


def test_absolute_targets_validation():
    with pytest.raises(ValueError):
        absolute_targets((0, 0), [1, 2, 3, 4], [1, 2, 3])
    with pytest.raises(ValueError):
        absolute_targets((0, 0), [1, 2, 3], [1, 2, 3])


def test_point_error_formula_8():
    assert point_error((1.0, 1.0), (4.0, 5.0)) == pytest.approx(5.0)


def test_route_progress():
    route = RouteProgress([(0, 0), (1, 0)], tolerance=0.2)
    assert route.current == (0, 0) and not route.finished
    assert not route.is_reached((0.25, 0))
    assert route.is_reached((0.1, 0.1))
    res = route.mark_reached((0.1, 0.1))
    assert res.index == 0 and res.error == pytest.approx(math.hypot(0.1, 0.1))
    route.mark_reached((1.0, 0.05))
    assert route.finished and route.current is None and not route.is_reached((1, 0))
    with pytest.raises(RuntimeError):
        route.mark_reached((0, 0))
    with pytest.raises(ValueError):
        RouteProgress([(0, 0)], tolerance=0)


def test_min_valid_range():
    ranges = [float('inf'), float('nan'), 0.05, 3.0, 1.2, 50.0]
    assert min_valid_range(ranges, 0.12, 30.0) == pytest.approx(1.2)
    assert min_valid_range([float('inf')], 0.1, 10) is None


def test_metrics_accumulate_and_csv(tmp_path):
    m = MissionMetrics(experiment_id='m0.8', safety_margin=0.8)
    for p in [(0, 0), (3, 4), (3, 6)]:
        m.add_position(p)
    m.add_range(None)
    m.add_range(1.5)
    m.add_range(0.9)
    m.add_range(2.0)
    m.add_point_error(0.1)
    m.add_point_error(0.15)
    assert m.flown_distance == pytest.approx(7)
    assert m.min_obstacle_distance == pytest.approx(0.9)
    assert m.max_point_error == pytest.approx(0.15)

    path = tmp_path / 'results.csv'
    m.append_csv(str(path))
    m.append_csv(str(path))
    lines = path.read_text(encoding='utf-8').strip().splitlines()
    assert len(lines) == 3 and lines[0].startswith('experiment_id')
    assert '0.100;0.150' in lines[1] and '_last_position' not in lines[0]


def test_distance_to_current():
    route = RouteProgress([(3.0, 4.0), (0, 0)], tolerance=0.2)
    assert route.distance_to_current((0, 0)) == pytest.approx(5.0)
    route.mark_reached((3, 4))
    route.mark_reached((0, 0))
    assert route.distance_to_current((0, 0)) == math.inf
