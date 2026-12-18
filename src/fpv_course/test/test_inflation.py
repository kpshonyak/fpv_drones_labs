import numpy as np
import pytest

from fpv_course.core.inflation import disk_offsets, inflate, release_zone


def test_zero_margin_keeps_map():
    occ = np.zeros((5, 5), bool)
    occ[2, 2] = True
    assert (inflate(occ, 0.0, 0.1) == occ).all()


def test_single_obstacle_becomes_disk():
    occ = np.zeros((21, 21), bool)
    occ[10, 10] = True
    blocked = inflate(occ, 0.5, 0.1)          # радіус 5 клітин
    rr, cc = np.nonzero(blocked)
    dist = np.hypot(rr - 10, cc - 10)
    assert dist.max() <= 5.0 + 1e-9
    assert blocked[10, 15] and blocked[13, 14]         # 3^2+4^2=25 - на межі
    assert not blocked[10, 16] and not blocked[14, 14]


def test_inflation_clipped_at_map_border():
    occ = np.zeros((4, 4), bool)
    occ[0, 0] = True
    blocked = inflate(occ, 0.2, 0.1)
    assert blocked[0, 2] and blocked[2, 0] and not blocked[3, 3]


def test_empty_map_stays_empty():
    assert not inflate(np.zeros((3, 3), bool), 1.0, 0.1).any()


def test_negative_radius_rejected():
    with pytest.raises(ValueError):
        disk_offsets(-0.1, 0.1)


def test_release_zone_frees_inflated_but_not_occupied():
    occ = np.zeros((11, 11), bool)
    occ[5, 0] = True
    blocked = inflate(occ, 0.4, 0.1)
    assert blocked[5, 3]
    freed = release_zone(blocked, occ, (5, 3), 0.3, 0.1)
    assert not freed[5, 3] and not freed[5, 1]
    assert freed[5, 0]                         # справжня стіна лишається
    assert blocked[5, 3]                       # вхідний масив не змінено
