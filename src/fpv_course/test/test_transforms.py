import math

import pytest

from fpv_course.core.transforms import IDENTITY, apply, apply_inverse, yaw_from_quaternion


def test_identity():
    assert apply(IDENTITY, (1.5, -2.0)) == pytest.approx((1.5, -2.0))


def test_translation_and_rotation_roundtrip():
    tf = (1.0, 2.0, math.pi / 2)
    assert apply(tf, (1.0, 0.0)) == pytest.approx((1.0, 3.0))
    for p in [(0, 0), (3.2, -1.1), (-5.1, 0.8)]:
        assert apply_inverse(tf, apply(tf, p)) == pytest.approx(p)


def test_yaw_from_quaternion():
    assert yaw_from_quaternion(0, 0, 0, 1) == pytest.approx(0)
    s = math.sin(math.pi / 4)
    assert yaw_from_quaternion(0, 0, s, s) == pytest.approx(math.pi / 2)


def test_compose_inverse_and_odom_to_map():
    from fpv_course.core.transforms import compose, inverse, odom_to_map_from_poses
    a = (1.0, -2.0, 0.3)
    assert compose(a, inverse(a)) == pytest.approx((0, 0, 0), abs=1e-12)
    # карта зсунута відносно одометрії на (0,7; 0,8) і повернута на 2°
    truth = (0.7, 0.8, math.radians(2))
    odom_base = (-5.0, 1.0, 0.4)
    map_base = compose(truth, odom_base)
    tf = odom_to_map_from_poses(map_base, odom_base)
    assert tf == pytest.approx(truth)
    assert apply(tf, (-8.2, -0.5)) == pytest.approx(apply(truth, (-8.2, -0.5)))
