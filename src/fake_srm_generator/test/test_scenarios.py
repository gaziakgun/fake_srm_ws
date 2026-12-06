"""Scenario motion, network model, optional J2735 fields and goal checks."""
import calendar
import json
from types import SimpleNamespace as NS

import pytest

from fake_srm_generator.scenario import Motion, Network
from fake_srm_generator.srm_builder import build_srm, j2735_time_fields, to_json
from fake_srm_generator.goal_check import check_goal
from fake_srm_generator.lanelet_path import PolylinePath, first_conflict, sequence_centerline


def test_motion_ahead_stop_and_oncoming():
    m = Motion('ahead', 100., 5., stop_at_s=2., stop_duration_s=3.)
    for _ in range(20):
        m.step(.1)
    assert m.s == pytest.approx(110.)
    for _ in range(30):
        s, v = m.step(.1)
    assert v == 0. and m.s == pytest.approx(110., abs=.6)
    for _ in range(20):
        s, v = m.step(.1)
    assert v == 5. and s > 115.
    o = Motion('oncoming', 300., 15.)
    o.step(1.)
    assert o.s == pytest.approx(285.)


def test_network_latency_drop_and_order():
    n = Network(.3, 0., 0., seed=1)
    n.submit(0., 'a')
    assert n.due(.29) == [] and n.due(.31) == ['a']
    n = Network(0., 0., .5, seed=3)
    for k in range(1000):
        n.submit(k, k)
    assert 400 < n.dropped < 600
    n = Network(.2, .15, 0., seed=5)
    for k in range(200):
        n.submit(k*.1, k)
    out = n.due(1e9)
    assert sorted(out) == list(range(200)) and out != list(range(200))      # reordered by jitter


def test_optional_fields_roundtrip_through_the_yield_parser():
    utc = calendar.timegm((2026, 12, 3, 12, 30, 15)) + .25
    minute, second = j2735_time_fields(utc)
    assert second == 15250 and minute == ((calendar.timegm((2026, 12, 3, 12, 30, 0)) -
                                           calendar.timegm((2026, 1, 1, 0, 0, 0))) // 60)
    msg = build_srm(lat=35., lon=-85., source_utc=utc, msg_count=130, heading_deg=90., speed_mps=15.)
    body = json.loads(to_json(msg))['srm']['value'][1]
    assert body['sequenceNumber'] == 2 and body['requestor']['position']['heading'] == 7200
    assert body['requestor']['position']['speed']['speed'] == 750
    legacy = json.loads(to_json(build_srm(lat=35., lon=-85.)))['srm']['value'][1]
    assert set(legacy) == {'requestor', 'requests'}


def goal(**kw):
    base = dict(initial_gap_m=160., ambulance_speed_mps=15., publish_rate_hz=10., max_duration_s=60.,
                pass_distance_m=220., lateral_offset_m=0., requestor_id=19, scenario='', stop_at_s=0.,
                stop_duration_s=0., path_lanelets='', conflict_eta_s=0., latency_mean_s=0., latency_jitter_s=0.,
                drop_rate=0., clock_skew_s=0.)
    base.update(kw)
    return NS(**base)


def test_goal_checks_for_scenarios():
    assert check_goal(goal(), 150., 20.) == []
    assert check_goal(goal(scenario='ahead', pass_distance_m=0.), 150., 20.) == []
    assert check_goal(goal(scenario='parallel', lateral_offset_m=60.), 150., 20.) == []
    assert check_goal(goal(lateral_offset_m=60.), 150., 20.)
    assert check_goal(goal(scenario='path'), 150., 20.)
    assert check_goal(goal(scenario='oncoming'), 150., 20., 'breadcrumb')
    assert check_goal(goal(scenario='nope'), 150., 20.)
    assert check_goal(goal(drop_rate=1.), 150., 20.)


def test_sequence_and_first_conflict():
    lines = {1: [(0., -100.), (0., 0.)], 2: [(0., 0.), (0., 100.)]}
    path = PolylinePath(sequence_centerline([1, 2], lines.get))
    route = PolylinePath([(-200., 50.), (200., 50.)])
    hit = first_conflict(path, route, 0.)
    assert hit[0] == pytest.approx(148., abs=1.) and hit[1] == pytest.approx(200., abs=2.)
    assert first_conflict(path, route, 250.) is None


def test_sequence_cuts_unconnected_lanelets():
    lines = {1: [(-100., 0.), (100., 0.)], 2: [(0., 5.), (0., 100.)]}
    pts = sequence_centerline([1, 2], lines.get)
    assert pts[0] == (-100., 0.) and (0., 0.) in pts and (100., 0.) not in pts and pts[-1] == (0., 100.)


def test_motion_parked_stands_then_restarts_by_time_or_on_demand():
    m = Motion('parked', 300., 10., restart_after_s=2., restart_accel_mps2=2.)
    for _ in range(19):
        s, v = m.step(.1)
    assert v == 0. and s == 300.
    for _ in range(11):
        s, v = m.step(.1)
    assert 0. < v <= 2.1 and s > 300.
    for _ in range(100):
        s, v = m.step(.1)
    assert v == 10.
    d = Motion('parked', 300., 8.)
    for _ in range(50):
        s, v = d.step(.1)
    assert v == 0. and d.started is None
    d.start()
    d.start()                                    # idempotent
    for _ in range(10):
        s, v = d.step(.1)
    assert v == pytest.approx(2., abs=.21) and s > 300.


def test_goal_checks_for_parked_scenes():
    assert check_goal(goal(scenario='parked', pass_distance_m=30., lateral_offset_m=-3.2, response_type='stationary',
                           vehicle_width_m=2.4, vehicle_length_m=7., restart_on_distance=True,
                           restart_within_m=0.), 150., 20.) == []
    assert check_goal(goal(scenario='parked'), 150., 20., 'breadcrumb')
    assert check_goal(goal(scenario='parked', response_type='ambulance'), 150., 20.)
    assert check_goal(goal(scenario='parked', vehicle_width_m=11.), 150., 20.)
    assert check_goal(goal(scenario='parked', restart_after_s=-1.), 150., 20.)
    assert check_goal(goal(scenario='ahead', restart_after_s=5.), 150., 20.)
    assert check_goal(goal(scenario='parked', second_length_m=float('nan')), 150., 20.)
