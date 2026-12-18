import numpy as np
import pytest

from fpv_course.core.grid import GridMap


def make(origin=(-1.0, -2.0), res=0.5, w=6, h=4):
    return GridMap(np.zeros((h, w)), res, *origin)


def test_world_to_cell_uses_floor_and_origin():
    g = make()
    assert g.world_to_cell(-1.0, -2.0) == (0, 0)
    assert g.world_to_cell(-0.51, -1.51) == (0, 0)
    assert g.world_to_cell(0.0, 0.0) == (4, 2)
    assert g.world_to_cell(-1.01, -2.0) == (0, -1)     # floor, а не int()


def test_cell_to_world_returns_center_and_roundtrip():
    g = make()
    assert g.cell_to_world(0, 0) == pytest.approx((-0.75, -1.75))
    for r in range(g.height):
        for c in range(g.width):
            assert g.world_to_cell(*g.cell_to_world(r, c)) == (r, c)


def test_from_flat_is_row_major_like_occupancy_grid():
    flat = [0, 1, 2, 3, 4, 5]
    g = GridMap.from_flat(flat, width=3, height=2, resolution=1.0, origin_x=0, origin_y=0)
    assert g.data[1, 0] == 3            # рядок 1 = друга рядок по y
    assert (g.width, g.height) == (3, 2)


def test_from_flat_rejects_wrong_size():
    with pytest.raises(ValueError):
        GridMap.from_flat([0, 0, 0], 2, 2, 1.0, 0, 0)


def test_invalid_resolution_and_shape():
    with pytest.raises(ValueError):
        GridMap(np.zeros((2, 2)), 0.0, 0, 0)
    with pytest.raises(ValueError):
        GridMap(np.zeros(4), 1.0, 0, 0)


def test_masks_and_bounds():
    g = GridMap(np.array([[0, 100], [-1, 70]]), 1.0, 0, 0)
    assert g.occupied_mask(65).tolist() == [[False, True], [False, True]]
    assert g.unknown_mask().tolist() == [[False, False], [True, False]]
    assert g.in_bounds((1, 1)) and not g.in_bounds((2, 0)) and not g.in_bounds((0, -1))


def test_expanded_to_include_keeps_data_and_world_positions():
    g = GridMap(np.array([[0, 100], [0, 0]]), 0.5, 0.0, 0.0)
    assert g.expanded_to_include([(0.2, 0.2)], padding=0.0) is g
    e = g.expanded_to_include([(-1.2, 2.3)], padding=0.0)
    assert e.origin_x <= -1.2 and e.origin_y == 0.0
    padded = g.expanded_to_include([], padding=1.0)
    assert (padded.width, padded.height) == (6, 6) and padded.origin_x == -1.0
    assert e.in_bounds(e.world_to_cell(-1.2, 2.3))
    r, c = e.world_to_cell(0.75, 0.25)          # колишня зайнята клітина
    assert e.data[r, c] == 100
    assert e.data[e.world_to_cell(-1.0, 2.0)] == -1   # нові клітини невідомі
    assert e.height * e.resolution >= 2.3
