import os
import sys

import pytest

sys.path.insert(0, os.path.dirname(__file__))
from fakes import make_snap  # noqa: E402

from ev_test_tools import checks as K  # noqa: E402
from ev_test_tools import commands as C  # noqa: E402


def run(chk, snaps, events=()):
    t = [0.0]
    chk.clock = lambda: t[0]
    for i, s in enumerate(snaps):
        t[0] += 0.1
        for when, name in events:
            if when == i:
                chk.event(name)
        chk.sample(s)
    chk.finish()
    return chk


def test_common_error_state_fails():
    chk = run(K.CHECKS['b']('b'), [make_snap(state='ERROR')])
    assert chk.verdict() == K.FAIL


def test_a_accepts_fast_resume_transition_after_successful_confirm():
    chk = K.A('a')
    chk.clock = lambda: 1.0
    chk.event('confirm_ok', state='WAITING_FOR_AMBULANCE')
    chk.sample(make_snap(state='IDLE'))  # RESUMING fit between monitor samples.
    chk.finish()
    assert chk.r['RESUMING after a successful confirm'][0] == K.PASS


def test_a_ignores_resuming_before_confirm_and_accepts_resuming_after_it():
    chk = K.A('a')
    chk.clock = lambda: 1.0
    chk.sample(make_snap(state='RESUMING'))
    chk.event('confirm_ok', state='STOPPING')
    chk.sample(make_snap(state='STOPPING'))
    chk.sample(make_snap(state='RESUMING'))
    chk.finish()
    assert chk.r['RESUMING after a successful confirm'][0] == K.PASS


def test_b_follow_pass_and_gap_fail():
    good = [make_snap(cls='AHEAD_MOVING', fb=dict(gap_m=-160.0))] * 3
    chk = run(K.CHECKS['b']('b'), good + [make_snap()] * 40, events=[(3, 'goal_end')])
    assert chk.verdict() == K.PASS
    chk = run(K.CHECKS['b']('b'), [make_snap(cls='AHEAD_MOVING', fb=dict(gap_m=-140.0))] + [make_snap()] * 40,
              events=[(1, 'goal_end')])
    assert chk.r['gap never below 150 m'][0] == K.FAIL


def test_f1_pass_speed_clearance_and_reset():
    snaps = ([make_snap(mo_state='APPROACH', clearance=1.4, lateral=0.4, ego_v=5.0)] * 3 +
             [make_snap(mo_state='PASSING', clearance=1.4, lateral=0.4, ego_v=2.0)] * 3 +
             [make_snap(mo_state='RESUME', lateral=0.4, ego_v=4.0), make_snap(mo_state='IDLE', lateral=0.0)])
    chk = run(K.CHECKS['f1']('f1'), snaps)
    assert chk.verdict() == K.PASS, chk.lines()
    chk = run(K.CHECKS['f1']('f1'), [make_snap(mo_state='PASSING', ego_v=3.0)])
    assert chk.r['pass speed at most 2.5 m/s'][0] == K.FAIL


def test_f2_pass_without_release_fails():
    chk = run(K.CHECKS['f2']('f2'), [make_snap(mo_state='HOLD_CLEARANCE', ego_v=0.0),
                                    make_snap(mo_state='PASSING', ego_v=2.0)])
    assert chk.r['no pass without the operator release'][0] == K.FAIL


def test_d_left_shift_fails_and_c_shift_fails():
    chk = run(K.CHECKS['d1']('d1'), [make_snap(state='STOPPING', tau=14.0, cls='ONCOMING', lateral=0.2)])
    assert chk.r['shift right only, at most 0.35 m'][0] == K.FAIL
    chk = run(K.CHECKS['c']('c'), [make_snap(mo_state='APPROACH')])
    assert chk.r['no Move Over shift or pass'][0] == K.FAIL


def test_manual_criteria_never_turn_into_pass():
    chk = run(K.CHECKS['e']('e'), [make_snap(cls='CROSSING', ego_v=0.0, limit=0.0)])
    assert chk.r['ego does not enter the junction area while CROSSING'][0] == K.MANUAL


def test_scenario_table():
    assert list(C.SCENARIOS) == ['a', 'b', 'c', 'd1', 'd2', 'e', 'f1', 'f2', 'g', 'p1', 'p2', 'p3', 'p4']
    assert 'p1' in __import__('ev_test_tools.runner', fromlist=['RUN_ALL']).RUN_ALL
    assert 'p4' == __import__('ev_test_tools.runner', fromlist=['RUN_ALL']).RUN_ALL[-1]
    assert C.SCENARIOS['g'][3] == C.GOAL_A and C.SCENARIOS['g'][5] and not C.SCENARIOS['g'][4]
    assert C.lateral_of(C.GOAL_F1) == -3.2 and C.lateral_of(C.GOAL_E) == 0.0
    assert set(K.CHECKS) == set(C.SCENARIOS)


@pytest.mark.skipif(not os.path.exists(C.DOC), reason='MANUAL_RUN.md not on this machine')
def test_commands_are_verbatim_in_manual_run():
    assert C.check_against_doc() == []
    assert C.doc_section('a').startswith('### a)') and 'Fail if' in C.doc_section('f')


def test_p1_requires_shoulder_hold_and_return():
    snaps = [make_snap(native_state='PULLING_OVER', yield_mode='PULL_OVER'),
             make_snap(native_state='WAITING_FOR_AMBULANCE', yield_mode='PULL_OVER'),
             make_snap(native_state='RETURNING', yield_mode='PULL_OVER'),
             make_snap(native_state='COMPLETED', yield_mode='PULL_OVER', actual_lateral=.1)]
    chk = run(K.CHECKS['p1']('p1'), snaps)
    assert chk.verdict() == K.PASS, chk.lines()


def test_p2_requires_in_lane_stop_without_shoulder_maneuver():
    chk = run(K.CHECKS['p2']('p2'), [make_snap(state='STOPPING', yield_mode='IN_LANE')])
    assert chk.verdict() == K.PASS, chk.lines()
    chk = run(K.CHECKS['p2']('p2'), [make_snap(state='STOPPING', yield_mode='PULL_OVER',
                                                native_state='PULLING_OVER')])
    assert chk.verdict() == K.FAIL


def test_p3_times_out_on_shoulder_then_returns():
    chk = K.CHECKS['p3']('p3')
    chk.event('srm_cancel')
    chk.sample(make_snap(native_state='WAITING_FOR_AMBULANCE', yield_mode='PULL_OVER',
                         srm_hold=dict(active=True, case='max_hold')))
    chk.sample(make_snap(native_state='RETURNING', yield_mode='PULL_OVER'))
    chk.finish()
    assert chk.verdict() == K.PASS, chk.lines()


def test_p4_watchdog_holds_without_automatic_return():
    chk = K.CHECKS['p4']('p4')
    chk.event('kill', mode='pulling_over', native_state='PULLING_OVER')
    chk.sample(make_snap(hb_mode='pulling_over', native_state='PULLING_OVER', alarm=True,
                         stopped=('cuip_v2x_emergency_yield_watchdog',), hb_age=1.0, ego_v=0.))
    chk.finish()
    assert chk.verdict() == K.PASS, chk.lines()


def test_cancel_after_s_is_validated_and_mode_indicators_are_present():
    from fake_srm_generator.goal_check import check_goal
    class G:
        scenario='behind'; initial_gap_m=250.; ambulance_speed_mps=10.; publish_rate_hz=10.
        max_duration_s=120.; pass_distance_m=200.; lateral_offset_m=0.; requestor_id=19
        cancel_after_s=0.; srm_cancel_after_s=65.; output_format='both'; stop_at_s=0.; stop_duration_s=0.
        conflict_eta_s=0.; latency_mean_s=0.; latency_jitter_s=0.; drop_rate=0.; clock_skew_s=0.
    assert check_goal(G(), 150., 20.) == []
    assert 'output_format: srm' in C.GOAL_P3
    assert 'srm_cancel_after_s:' not in C.GOAL_P3
    snap = make_snap(yield_mode='PULL_OVER', native_state='WAITING_FOR_AMBULANCE')
    assert snap['yield_mode'] == 'PULL_OVER' and snap['native_state'] == 'WAITING_FOR_AMBULANCE'
    assert snap['shoulder_id'] == 2011728


def test_p1_incomplete_departure_is_not_a_completed_return():
    chk = run(K.P1('p1'), [make_snap(native_state='PULLING_OVER'),
        make_snap(native_state='WAITING_FOR_AMBULANCE'), make_snap(native_state='RETURNING')])
    assert chk.verdict() == K.FAIL


def test_p4_fails_if_the_ego_moves_again_under_the_watchdog():
    chk = K.P4('p4')
    chk.event('kill')
    chk.sample(make_snap(alarm=True, ego_v=0., stopped=('cuip_v2x_emergency_yield_watchdog',)))
    chk.sample(make_snap(alarm=True, ego_v=1., stopped=('cuip_v2x_emergency_yield_watchdog',)))
    chk.finish()
    assert chk.verdict() == K.FAIL
