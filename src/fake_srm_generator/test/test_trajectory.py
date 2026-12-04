import math
from fake_srm_generator.trajectory import (
    Breadcrumb, enu_yaw_to_j2735_heading_deg, local_xy_to_latlon)


def test_backward_extrapolation_straight():
    b = Breadcrumb()
    b.update(10.0, 5.0, 0.0)            # facing east
    x, y, yaw = b.pose_at(-50.0)
    assert math.isclose(x, -40.0) and math.isclose(y, 5.0) and math.isclose(yaw, 0.0)


def test_follows_curve():
    b = Breadcrumb(min_step_m=0.1)
    # drive east 10 m, then north 10 m
    for i in range(101):
        b.update(i * 0.1, 0.0, 0.0)
    for i in range(1, 101):
        b.update(10.0, i * 0.1, math.pi / 2)
    assert math.isclose(b.ego_s, 20.0, abs_tol=1e-6)
    x, y, yaw = b.pose_at(15.0)          # halfway up the north leg
    assert math.isclose(x, 10.0, abs_tol=1e-6) and math.isclose(y, 5.0, abs_tol=1e-6)
    assert math.isclose(yaw, math.pi / 2, abs_tol=1e-6)
    x, y, _ = b.pose_at(5.0)             # on the east leg
    assert math.isclose(x, 5.0, abs_tol=1e-6) and math.isclose(y, 0.0, abs_tol=1e-6)


def test_heading_convention():
    assert math.isclose(enu_yaw_to_j2735_heading_deg(0.0), 90.0)          # east
    assert math.isclose(enu_yaw_to_j2735_heading_deg(math.pi / 2), 0.0)   # north
    assert math.isclose(enu_yaw_to_j2735_heading_deg(math.pi), 270.0)     # west


def test_latlon_scale():
    lat, lon = local_xy_to_latlon(0.0, 1000.0, 35.0, -85.3)
    assert 0.0089 < lat - 35.0 < 0.0091          # ~1 km north
    lat, lon = local_xy_to_latlon(1000.0, 0.0, 35.0, -85.3)
    assert 0.0109 < lon + 85.3 < 0.0111          # ~1 km east at 35N


def test_ambulance_ahead_and_lateral_offset():
    from fake_srm_generator.trajectory import ambulance_pose
    b = Breadcrumb(min_step_m=0.1)
    for i in range(101):
        b.update(i * 0.1, 0.0, 0.0)       # ego drove 10 m east, now at (10,0)
    # behind, on path
    x, y, _ = ambulance_pose(b, 4.0, 10.0, 0.0, 0.0, 10.0)
    assert math.isclose(x, 4.0, abs_tol=1e-6) and math.isclose(y, 0.0, abs_tol=1e-6)
    # ahead, extrapolated along ego heading
    x, y, _ = ambulance_pose(b, 25.0, 10.0, 0.0, 0.0, 10.0)
    assert math.isclose(x, 25.0, abs_tol=1e-6) and math.isclose(y, 0.0, abs_tol=1e-6)
    # +3.5 m lateral = left of travel direction (north when heading east)
    x, y, _ = ambulance_pose(b, 25.0, 10.0, 0.0, 0.0, 10.0, lateral_offset=3.5)
    assert math.isclose(y, 3.5, abs_tol=1e-6)


def test_overtake_with_stopping_ego():
    """Ego slows to a stop (yield), ambulance must pass and get pass_distance ahead."""
    from fake_srm_generator.trajectory import ambulance_pose
    b = Breadcrumb(min_step_m=0.3)
    dt, ego_x, ego_v, v_amb = 0.1, 0.0, 10.0, 15.0
    b.update(ego_x, 0.0, 0.0)
    amb_s, passed, t = b.ego_s - 80.0, False, 0.0
    while t < 120:
        ego_v = max(0.0, ego_v - 1.0 * dt) if t > 3 else ego_v   # brake after 3 s
        ego_x += ego_v * dt
        b.update(ego_x, 0.0, 0.0)
        lx, ly, ls = b.pts[-1]
        ego_s = ls + abs(ego_x - lx)
        amb_s += v_amb * dt
        gap = ego_s - amb_s
        ambulance_pose(b, amb_s, ego_x, 0.0, 0.0, ego_s)
        passed = passed or gap < 0
        if -gap >= 50.0:
            break
        t += dt
    assert passed and -gap >= 50.0 and t < 30
