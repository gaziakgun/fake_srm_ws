"""ambulance_path_source=lanelet geometry (pure Python)."""
import math

import pytest

from fake_srm_generator.lanelet_path import PolylinePath, build_centerline

# Straight road along +x: lanelet 1 = [-100, 0], 2 = [0, 100], 3 = [100, 200];
# 9 is a turning predecessor of 1 that must lose against 1's straight predecessor 0.
CENTER = {0: [(-200., 0.), (-100., 0.)], 1: [(-100., 0.), (0., 0.)], 2: [(0., 0.), (100., 0.)],
          3: [(100., 0.), (200., 0.)], 9: [(-100., -100.), (-100., 0.)]}
PRED = {1: [9, 0], 0: [], 2: [1], 3: [2], 9: []}


def build(route, back):
    return build_centerline(route, CENTER.__getitem__, PRED.__getitem__, back)


def test_route_only_when_no_extension_is_needed():
    pts, ids = build([2, 3], 0.)
    assert ids == [2, 3] and pts[0] == (0., 0.) and pts[-1] == (200., 0.)


def test_extends_backwards_over_the_straightest_predecessor():
    pts, ids = build([2, 3], 150.)
    assert ids == [0, 1, 2, 3] and pts[0] == (-200., 0.)


def test_stops_when_there_is_no_predecessor():
    _, ids = build([2, 3], 1000.)
    assert ids == [0, 1, 2, 3]


def test_empty_route_is_rejected():
    with pytest.raises(ValueError):
        build([], 10.)


def test_pose_at_and_extrapolation():
    path = PolylinePath([(0., 0.), (10., 0.), (10., 10.)])
    assert path.length == 20.
    assert path.pose_at(5.)[:2] == (5., 0.)
    x, y, yaw = path.pose_at(15.)
    assert (x, y) == (10., 5.) and yaw == pytest.approx(math.pi/2)
    assert path.pose_at(-5.)[:2] == (-5., 0.)      # straight back from the start
    assert path.pose_at(25.)[:2] == pytest.approx((10., 15.))


def test_projection_of_a_pulled_over_ego_stays_on_the_lane():
    path = PolylinePath([(0., 0.), (100., 0.)])
    s = path.project(40., -3.)                     # ego 3 m right of the centerline
    assert s == pytest.approx(40.)
    x, y, _ = path.offset(s, 0.)
    assert math.hypot(x-40., y+3.) == pytest.approx(3.)   # ambulance passes 3 m beside


def test_projection_beyond_the_ends_extrapolates():
    path = PolylinePath([(0., 0.), (100., 0.)])
    assert path.project(-20., 1.) == pytest.approx(-20.)
    assert path.project(130., 1.) == pytest.approx(130.)


def test_projection_hint_window_keeps_the_right_lap():
    # A U-shaped path: the point (50, 5) is near both legs; the hint chooses.
    path = PolylinePath([(0., 0.), (100., 0.), (100., 10.), (0., 10.)])
    assert path.project(50., 4., hint_s=50.) == pytest.approx(50.)
    assert path.project(50., 6., hint_s=160.) == pytest.approx(160.)


def test_lateral_offset_is_to_the_left():
    path = PolylinePath([(0., 0.), (100., 0.)])
    assert path.offset(10., 3.5)[:2] == pytest.approx((10., 3.5))
