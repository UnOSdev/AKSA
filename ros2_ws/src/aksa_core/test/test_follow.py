"""Offline tests of the FOLLOW geometry (no ROS)."""
import math

import pytest

from aksa_core.follow import TargetTracker, orbit_aim_point, orbit_direction


def test_aim_point_is_on_the_circle_ahead_of_the_plane():
    centre, radius = (200.0, 50.0), 45.0
    plane = (centre[0] + radius, centre[1])  # north of the centre, on the circle
    aim = orbit_aim_point(plane, centre, radius, +1, lead=40.0)
    assert math.hypot(aim[0] - centre[0], aim[1] - centre[1]) == pytest.approx(radius)
    assert aim[1] > centre[1]  # clockwise from north goes east
    angle = math.atan2(aim[1] - centre[1], aim[0] - centre[0])
    assert angle == pytest.approx(40.0 / radius)
    back = orbit_aim_point(plane, centre, radius, -1, lead=40.0)
    assert back[1] < centre[1]


def test_aim_point_far_away_still_lies_on_the_circle():
    centre = (0.0, 0.0)
    aim = orbit_aim_point((500.0, -300.0), centre, 45.0, +1, 40.0)
    assert math.hypot(*aim) == pytest.approx(45.0)


def test_direction_agrees_with_the_plane_velocity():
    centre = (0.0, 0.0)
    plane = (45.0, 0.0)  # north of the centre
    assert orbit_direction(plane, centre, (0.0, 14.0)) == +1   # heading east: clockwise
    assert orbit_direction(plane, centre, (0.0, -14.0)) == -1
    assert orbit_direction(plane, centre, (0.0, 0.0)) == +1


def test_stationary_target_has_zero_velocity():
    t = TargetTracker()
    for k in range(8):
        t.add(2.0 * k, 100.0 + (-1) ** k * 1.0, 50.0 + (-1) ** k * 1.0)  # 1 m of noise
    assert t.speed() < 0.5
    assert t.position(100.0) == pytest.approx((100.0, 50.0), abs=1.5)


def test_moving_target_velocity_and_extrapolation():
    t = TargetTracker()
    for k in range(8):
        t.add(2.0 * k, 100.0 + 3.0 * 2.0 * k, 50.0)  # 3 m/s north
    vn, ve = t.velocity()
    assert vn == pytest.approx(3.0, abs=0.05) and ve == pytest.approx(0.0, abs=0.05)
    # 4 s after the last report it is 12 m further on; after a long silence it stops being extrapolated
    assert t.position(14.0 + 4.0)[0] == pytest.approx(100.0 + 3.0 * 14.0 + 12.0, abs=0.2)
    assert t.position(14.0 + 100.0)[0] == pytest.approx(100.0 + 3.0 * 14.0 + 30.0, abs=0.2)


def test_few_or_close_samples_count_as_not_moving():
    t = TargetTracker()
    t.add(0.0, 0.0, 0.0)
    t.add(1.0, 5.0, 0.0)
    assert t.velocity() == (0.0, 0.0)
    assert t.age(10.0) == pytest.approx(9.0)
    assert TargetTracker().position(0.0) is None
