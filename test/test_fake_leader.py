import math

import pytest

from robot_conga.fake_leader_node import fake_leader_pose


def test_nothing_before_start_delay():
    assert fake_leader_pose(2.9, 0.1, 20.0, 0.0, 3.0) == (0.0, 0.0, 0.0)
    assert fake_leader_pose(2.9, 0.1, 20.0, 1.5, 3.0) == pytest.approx((0.0, 0.0, 0.0))


def test_straight_along_x():
    assert fake_leader_pose(13.0, 0.1, 20.0, 0.0, 3.0) == pytest.approx((1.0, 0.0, 0.0))


def test_left_circle():
    r = 1.0
    t_quarter = 3.0 + (math.pi / 2 * r) / 0.1  # quarter circle of arc length pi/2
    assert fake_leader_pose(t_quarter, 0.1, 100.0, r, 3.0) == pytest.approx((1.0, 1.0, math.pi / 2))


def test_freezes_after_move_time():
    end = fake_leader_pose(23.0, 0.1, 20.0, 0.0, 3.0)
    assert end == pytest.approx((2.0, 0.0, 0.0))
    assert fake_leader_pose(60.0, 0.1, 20.0, 0.0, 3.0) == end
    assert fake_leader_pose(60.0, 0.1, 20.0, 1.5, 3.0) == fake_leader_pose(23.0, 0.1, 20.0, 1.5, 3.0)
