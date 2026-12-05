"""Perturbation options of the generator (EV classifier conflict tests)."""
import math

import pytest
from types import SimpleNamespace

from fake_srm_generator.bsm_builder import accuracy_codes, build_bsm
from fake_srm_generator.perturbations import (biased_kinematics, bsm_accuracy, bsm_noise_sigma, check_goal,
                                              noisy_xy, offset_xy, rotated_id, second_station_id, srm_offset_m)


def goal(**kw):
    base = dict(srm_position_offset_m=0., srm_position_drift_mps=0., srm_offset_start_s=0., srm_offset_end_s=0.,
                srm_offset_max_m=0., bsm_speed_bias_mps=0., bsm_heading_bias_deg=0., second_vehicle=False,
                second_station_id=0, second_longitudinal_m=0., second_lateral_m=0., second_rotate_ids=False,
                second_rotation_phase_s=0., requestor_id=19, bsm_accuracy_m=0., bsm_position_noise_m=0.)
    base.update(kw)
    return SimpleNamespace(**base)


def test_constant_srm_offset_and_window():
    assert srm_offset_m(5., 15.) == 15.
    assert srm_offset_m(5., 15., end_s=50.) == 15.
    assert srm_offset_m(50., 15., end_s=50.) == 0.          # removed mid-run
    assert srm_offset_m(2., 15., start_s=3.) == 0.
    assert srm_offset_m(0., 0.) == 0.


def test_srm_drift_grows_and_caps():
    # 0 -> 20 m over 20 s from t = 10 s
    vals = [srm_offset_m(t, 0., 1., start_s=10., max_m=20.) for t in (9., 10., 15., 20., 30., 60.)]
    assert vals == [0., 0., 5., 10., 20., 20.]
    assert srm_offset_m(30., 0., -1., start_s=10., max_m=20.) == -20.


def test_offset_moves_along_heading_and_left():
    x, y = offset_xy(10., 20., math.pi/2, 15.)             # heading north (ENU yaw 90 deg)
    assert math.isclose(x, 10., abs_tol=1e-9) and math.isclose(y, 35.)
    x, y = offset_xy(0., 0., 0., 0., 3.)                   # 3 m left of an eastbound vehicle
    assert math.isclose(x, 0., abs_tol=1e-9) and math.isclose(y, 3.)


def test_bsm_bias_changes_reported_kinematics_only():
    assert biased_kinematics(90., 15., 0., 5.) == (90., 20.)
    assert biased_kinematics(350., 15., 45., 0.) == (35., 15.)
    assert biased_kinematics(10., 2., 0., -5.) == (10., 0.)   # never negative


def test_second_vehicle_ids_and_rotation():
    assert second_station_id(19) == 20 and second_station_id(19, 77) == 77
    assert second_station_id(4294967295) == 0
    assert [rotated_id(20, t) for t in (0., 30.)] == [20, 20]                 # stable
    assert [rotated_id(20, t, 8.) for t in (0., 8., 17.)] == [20, 1020, 2020]
    # phase: the second vehicle rotates 4 s before the first
    assert [rotated_id(20, t, 8., 4.) for t in (0., 4., 12.)] == [20, 1020, 2020]
    # the two vehicles' rotated ids never collide
    first = {rotated_id(19, t, 8.) for t in range(0, 200)}
    second = {rotated_id(20, t, 8., 4.) for t in range(0, 200)}
    assert not first & second


def test_goal_validation():
    assert check_goal(goal()) == []
    assert check_goal(goal(srm_position_offset_m=15., srm_offset_end_s=50.)) == []
    assert check_goal(goal(srm_position_drift_mps=1., srm_offset_max_m=20.)) == []
    assert check_goal(goal(second_vehicle=True, second_lateral_m=3., second_rotate_ids=True)) == []
    assert check_goal(goal(srm_position_offset_m=float('nan'))) == ['srm_position_offset_m finite']
    assert check_goal(goal(srm_offset_start_s=10., srm_offset_end_s=5.))
    assert check_goal(goal(srm_offset_max_m=-1.))
    assert check_goal(goal(bsm_speed_bias_mps=60.))
    assert check_goal(goal(second_vehicle=True))                                  # no offset
    assert check_goal(goal(second_vehicle=True, second_lateral_m=30.))
    assert check_goal(goal(second_vehicle=True, second_lateral_m=3., second_station_id=19))


def test_bsm_accuracy_codes_and_message():
    assert accuracy_codes(1.) == {'semiMajor': 20, 'semiMinor': 20, 'orientation': 0}
    assert accuracy_codes(.5)['semiMajor'] == 10
    assert accuracy_codes(20.)['semiMajor'] == 254          # >= 12.7 m
    assert accuracy_codes(-1.) == {'semiMajor': 255, 'semiMinor': 255, 'orientation': 65535}
    core = build_bsm(lat=35., lon=-85., accuracy_m=2.)['value'][1]['coreData']
    assert core['accuracy']['semiMajor'] == 40
    assert 'accuracy' not in build_bsm(lat=35., lon=-85.)['value'][1]['coreData']
    assert bsm_accuracy(0.) is None and bsm_accuracy(1.5) == 1.5 and bsm_accuracy(-1.) == -1.


def test_bsm_noise_matches_the_accuracy_unless_overridden():
    import random
    import statistics
    assert bsm_noise_sigma(1., 0.) == 1.         # matching
    assert bsm_noise_sigma(1., 2.) == 2.         # explicit
    assert bsm_noise_sigma(1., -1.) == 0.        # none
    assert bsm_noise_sigma(-1., 0.) == 0.        # unavailable accuracy: no noise
    assert noisy_xy(3., 4., 0., random.Random(1)) == (3., 4.)
    rnd = random.Random(7)
    pts = [noisy_xy(0., 0., 2., rnd) for _ in range(4000)]
    assert statistics.pstdev(p[0] for p in pts) == pytest.approx(2., rel=.06)
    assert statistics.pstdev(p[1] for p in pts) == pytest.approx(2., rel=.06)


def test_accuracy_goal_validation():
    assert check_goal(goal(bsm_accuracy_m=2., bsm_position_noise_m=1.)) == []
    assert check_goal(goal(bsm_accuracy_m=13.))
    assert check_goal(goal(bsm_position_noise_m=25.))
    assert check_goal(goal(bsm_accuracy_m=math.nan))
