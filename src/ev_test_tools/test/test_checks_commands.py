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
    assert list(C.SCENARIOS) == ['a', 'b', 'c', 'd1', 'd2', 'e', 'f1', 'f2', 'g']
    assert C.SCENARIOS['g'][3] == C.GOAL_A and C.SCENARIOS['g'][5] and not C.SCENARIOS['g'][4]
    assert C.lateral_of(C.GOAL_F1) == -3.2 and C.lateral_of(C.GOAL_E) == 0.0
    assert set(K.CHECKS) == set(C.SCENARIOS)


@pytest.mark.skipif(not os.path.exists(C.DOC), reason='MANUAL_RUN.md not on this machine')
def test_commands_are_verbatim_in_manual_run():
    assert C.check_against_doc() == []
    assert C.doc_section('a').startswith('### a)') and 'Fail if' in C.doc_section('f')
