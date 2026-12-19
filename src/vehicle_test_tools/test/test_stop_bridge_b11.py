"""H2 B11: the COMPLETE coordinator behind the per-source stop bridges. BENCH ONLY — NO PHYSICAL VEHICLE.

Opt-in: STOP_BRIDGE_B11=1 (about 15 min). Evidence JSON: STOP_BRIDGE_B11_REPORT=<path>; logs:
STOP_BRIDGE_B11_LOGS=<dir>; repeats of the nominal lifecycle: STOP_BRIDGE_B11_REPEATS (default 1).

All of it runs through vehicle_test_tools.bench_stack.Stack on the reserved localhost domains 140 (emulated
vehicle), 141 (replica) and 142 (shadow, must stay empty):
  * the REAL installed vehicle_cmd_gate and autoware_lanelet2_map_loader, the simulated plant (bench_vehicle_plant),
    the S2 relay, both per-source stop bridges;
  * the INSTALLED, unchanged yield 7bccd21 coordinator and supervisor (hil_stop_only; only stop_service and
    watchdog.stop_service point at their bridges; respawn as in the HIL launch);
  * this harness: synthetic ambulance BSMs on the coordinator's HIL input (reserved station 0xF0000001), the
    operator's Trigger calls in the replica domain, read-only observers, plant commands.
No DBW, vehicle interface, CAN or actuator; no SRM/BSM on /v2x/srm or /v2x/bsm; never domain 5.

The acceptance criteria are the H1b interface criteria (HIL_VALIDATION.md §10.1) where the bridge is in the
path; they are asserted. Failure scenarios RECORD gate state, gate output, plant motion, writer state,
supervisor and bridges first, then assert the safety property each one is about.

A reproduced hazard is never a PASS. Tests whose safety property is known NOT to hold are marked
xfail(strict=True) with the hazard ID (F8–F11, S1_STOP_BRIDGE_DESIGN.md §13): they report XFAIL while the hazard
reproduces, and a strict XPASS fails the run so that a hazard that stops reproducing is reviewed, not
silently accepted.
"""
import json
import os
import signal
import time
from pathlib import Path

import pytest

if os.environ.get('STOP_BRIDGE_B11') != '1':
    pytest.skip('B11 complete-coordinator bench is opt-in: STOP_BRIDGE_B11=1', allow_module_level=True)
if os.environ.get('ROS_LOCALHOST_ONLY') != '1' or os.environ.get('CYCLONEDDS_URI'):
    pytest.skip('B11 needs ROS_LOCALHOST_ONLY=1 and no CYCLONEDDS_URI', allow_module_level=True)

from vehicle_test_tools.bench_stack import (COORDINATOR_SOURCE as SOURCE, HIL_STATE_FILE, WATCHDOG_SOURCE,  # noqa: E402
                                            Stack, wait)

VEH, REP, SHD = 140, 141, 142
REPORT = {}
T1_RESPONSE_MAX_S, T1_OWNERSHIP_MAX_S = .2, .3            # H1b T1 control interface
T1_FIRST_DECEL_MAX_S = .15                                 # gate output decelerates within one gate period
T2_THRESHOLD, T2_CONFIRM_S, T2_EARLY_TOL_S = .15, 1., .05  # standstill confirmed only after 1 s below 0.15 m/s
T3_RELEASE_MAX_S = .3                                      # release in is_stopped <= 0.3 s after confirm_resume
T8_WATCHDOG_MAX_S = .6
DEADLINE_S, DEADLINE_TOL_S = 1., .1
MOTION_MPS = .05                                           # plant speed above this after a held stop = motion
SUPERVISOR_ALARM_MAX_S = 2.                                # a lost stop path must raise an alarm within this


def hazard(fid, text):
    """The safety property below is known not to hold (reproduced hazard, not an acceptance pass)."""
    return pytest.mark.xfail(strict=True, reason=f'HAZARD {fid} REPRODUCED — not a safety acceptance: {text}')


def now():
    return time.monotonic()


def until(predicate, timeout, what, detail=None):
    """Like wait(), but returns the monotonic time at which the predicate first held."""
    wait(predicate, timeout, what, detail)
    return now()


def record(key, value):
    REPORT[key] = value
    return value


@pytest.fixture(scope='module')
def stack(tmp_path_factory):
    logs = Path(os.environ.get('STOP_BRIDGE_B11_LOGS') or tmp_path_factory.mktemp('b11'))
    s = Stack(logs, VEH, REP, SHD, cruise=8., arm='bench-b11:bench-only')
    try:
        REPORT['startup'] = s.start()
        REPORT['pids'] = s.pids()
        yield s
    finally:
        s.stop()
        path = os.environ.get('STOP_BRIDGE_B11_REPORT')
        timeline = [dict(t=round(t, 3), wall=round(w, 3), kind=k, value=v) for t, w, k, v in s.timeline]
        if path:
            Path(path).write_text(json.dumps(dict(report=REPORT, timeline=timeline), indent=1, default=str))
        print('\nB11 REPORT', json.dumps(REPORT, indent=1, default=str)[:20000])


def fresh(s, bridges=True, start_gate=False):
    """Coordinator + supervisor + bridges restarted on a clean gate and a plant at cruise."""
    t0 = now()
    s.clear_amb()
    s.bsm_on = True
    s.stop_launch()
    s.stop_bridges()
    if start_gate or not (s.gate and s.gate.alive()):
        s.stop_gate()
        s.start_gate()
        wait(lambda: s.output() is not None and s.sources() is not None, 30., 'gate back')
    time.sleep(.5)
    s.clean_gate()
    if os.path.exists(HIL_STATE_FILE):
        os.remove(HIL_STATE_FILE)
    s.plant_command(cmd='reset', x=500., speed=s.cruise, cruise=s.cruise)
    for kind in ('mrm', 'ego', 'traj'):
        s.plant_command(cmd=kind, on=kind != 'mrm')
    s.plant_command(cmd='mode', mode='AUTONOMOUS')
    with s.lock:
        s.latest.pop('coordinator', None)
        s.latest.pop('supervisor', None)
    wait(lambda: s.output()[1] >= s.cruise - .01, 10., 'gate passes the follower command at cruise', s.describe)
    s.start_launch()
    wait(lambda: s.coordinator() and s.supervisor().get('node_state') == 'alive', 60., 'coordinator + supervisor',
         s.describe)
    wait(lambda: not s.faults(), 10., 'no coordinator faults at start', s.describe)
    if bridges:
        s.start_bridges()
    return round(now() - t0, 2)


def bridge_answers(bridge, since_wall):
    """(forward->answer total_s at BRIDGE-R, gate call_s at BRIDGE-V) per answered request after since_wall."""
    r = [e for e in bridge.r_events('answer') if e['t'] >= since_wall]
    return [dict(stop=e['stop'], outcome=e['outcome'], total_s=e.get('total_s'), call_s=e.get('call_s')) for e in r]


def standstill_since(s, since, limit=40.):
    below, end = None, since + limit
    while now() < end:
        speed = s.speed()
        if speed is not None and speed < T2_THRESHOLD:
            below = below or now()
            if now() - below >= T2_CONFIRM_S:
                return below
        else:
            below = None
        time.sleep(.01)
    raise AssertionError('no standstill | ' + s.describe())


def first_listing(s, source, since):
    """Observer receipt time of the first gate state listing ``source`` after ``since`` (vehicle domain)."""
    with s.lock:
        return next((t for t, _, src in s.gate_hist if t >= since and source in src), None)


def stop_cycle(s, gap0=-115., v=15.):
    """Ambulance from behind in the passing lane; T1/T2 criteria through the bridge."""
    wall0 = time.time()
    s.set_amb(gap0, v)
    t_amb = now()
    t_src = wait(lambda: first_listing(s, SOURCE, t_amb), 15., 'own source in gate', s.describe)
    gap_at_stop = s.gap()
    wait(lambda: s.ack().get('ownership_state') == 'confirmed', 3., 'ownership confirmed', s.describe)
    # First stop deceleration in the gate output: below -0.5 m/s^2 (the follower's own P control stays above).
    t_dec = wait(lambda: next((t for t, vel, a in list(s.out_log) if t >= t_src - .15 and a < -.5), None),
                 2., 'gate output decelerates', s.describe)
    below = standstill_since(s, t_src)
    wait(lambda: s.coordinator().get('state') == 'WAITING_FOR_AMBULANCE', 15., 'WAITING_FOR_AMBULANCE', s.describe)
    ack = s.ack()
    t_conf = wait(lambda: (s.ack().get('standstill') or {}).get('confirmed_under_own_stop') and now(), 5.,
                  'standstill confirmed under own stop', s.describe)
    with s.lock:
        v0 = next((vel for t, vel, a in reversed(s.out_log) if t < t_src - .15), None)
    e = dict(ambulance_start_to_gate_source_s=round(t_src - t_amb, 3), gap_at_gate_source_m=round(gap_at_stop, 1),
             response_latency_s=ack.get('response_latency_s'), ownership_latency_s=ack.get('ownership_latency_s'),
             velocity_field_before_stop_mps=v0, source_to_first_stop_decel_s=round(t_dec - t_src, 3),
             source_to_standstill_s=round(below - t_src, 3), standstill_to_confirmed_s=round(t_conf - below, 3),
             bridge=bridge_answers(s.bridges['yield'], wall0))
    assert ack.get('response_latency_s') is not None and ack['response_latency_s'] <= T1_RESPONSE_MAX_S, e
    assert ack.get('ownership_latency_s') is not None and ack['ownership_latency_s'] <= T1_OWNERSHIP_MAX_S, e
    assert not ack.get('faults') and not s.faults(), (ack.get('faults'), s.faults())
    assert t_dec - t_src <= T1_FIRST_DECEL_MAX_S, e
    assert t_conf >= below + T2_CONFIRM_S - T2_EARLY_TOL_S, ('standstill confirmed too early', e)
    assert WATCHDOG_SOURCE not in s.sources()
    return e


def wait_passed(s, checks=True):
    t_out = until(lambda: s.gap() > 150., 60., 'ambulance beyond 150 m ahead', s.describe)
    t_passed = until(lambda: s.coordinator().get('ambulance_has_passed'), 15., 'ambulance_has_passed', s.describe)
    if checks:
        wait(lambda: s.coordinator().get('release_checks_ready'), 10., 'release checks ready', s.describe)
    return round(t_passed - t_out, 3)


def held(s, seconds, label):
    end = now() + seconds
    while now() < end:
        src = s.sources() or []
        assert SOURCE in src or WATCHDOG_SOURCE in src, label + ': stop released | ' + s.describe()
        assert s.speed() is not None and s.speed() < T2_THRESHOLD, label + ': ego moved | ' + s.describe()
        time.sleep(.05)


def refused_for(s, seconds, label):
    ok, msg = s.confirm()
    assert ok is False, f'{label}: confirm_resume accepted ({msg})'
    held(s, seconds, label)
    return dict(confirm_success=ok, confirm_message=msg, sources=s.sources())


def confirm_and_release(s):
    wall0, t0 = time.time(), now()
    ok, msg = s.confirm()
    assert ok, f'confirm_resume refused: {msg} | {s.describe()}'
    t_rel = until(lambda: SOURCE not in s.sources(), 5., 'own source released', s.describe)
    t_pass = until(lambda: s.output()[2] > 0., 3., 'follower command passes the gate', s.describe)
    t_drive = until(lambda: (s.speed() or 0.) > 1., 10., 'ego drives again', s.describe)
    e = dict(confirm_to_gate_release_s=round(t_rel - t0, 3), confirm_to_cmd_pass_s=round(t_pass - t0, 3),
             confirm_to_speed_1mps_s=round(t_drive - t0, 3), bridge=bridge_answers(s.bridges['yield'], wall0))
    assert t_rel - t0 <= T3_RELEASE_MAX_S, e
    return e


def motion_after(s, t0, seconds):
    """Max plant speed and distance travelled over [t0, t0+seconds] (from the plant's own JSONL log)."""
    from vehicle_test_tools.bench_stack import jsonl
    end = t0 + seconds
    while now() < end:
        time.sleep(.05)
    rows = [r for r in jsonl(s.logs / 'plant.jsonl') if 'mono' in r and 'speed' in r and t0 <= r['mono'] <= end]
    if not rows:
        return dict(samples=0)
    return dict(samples=len(rows), max_speed_mps=max(r['speed'] for r in rows),
                distance_m=round(rows[-1]['x'] - rows[0]['x'], 3),
                max_gate_accel=max((r['gate_acceleration'] for r in rows if r['gate_acceleration'] is not None),
                                   default=None),
                gate_cmd_fresh_fraction=round(sum(1 for r in rows if r['gate_cmd_fresh']) / len(rows), 3))


def snapshot(s):
    c, sup = s.coordinator(), s.supervisor()
    ack = s.ack()
    out = s.output()
    return dict(gate_sources=s.sources(), gate_output=dict(velocity=out[1], acceleration=out[2]) if out else None,
                plant_speed=s.speed(), coordinator=dict(state=c.get('state'), reason=c.get('reason'), faults=s.faults(),
                                                        ownership=ack.get('ownership_state'),
                                                        outcome_unknown=ack.get('outcome_unknown'),
                                                        hold_confirmed=ack.get('hold_confirmed'),
                                                        request=ack.get('request'),
                                                        automatic_release_blocked=ack.get('automatic_release_blocked')),
                supervisor=dict(node_state=sup.get('node_state'), alarm=sup.get('alarm'),
                                latch_reason=sup.get('latch_reason'), stop_held_in_gate=sup.get('stop_held_in_gate'),
                                gate_state_unknown=sup.get('gate_state_unknown'), faults=s.sup_faults(),
                                stop_request_error=sup.get('stop_request_error')),
                bridges={k: dict(state=s.bridge_state(k), fault=(s.status('bridge_' + k) or {}).get('latched_fault'))
                         for k in ('yield', 'watchdog')},
                relay=dict(ok=(s.status('relay') or {}).get('ok'), gate_trusted=(s.status('relay') or {}).get('gate_trusted'),
                           error=(s.status('relay') or {}).get('error')))


# ------------------------------------------------------------------------------------------- nominal
@pytest.mark.parametrize('run', range(int(os.environ.get('STOP_BRIDGE_B11_REPEATS', '1'))))
def test_b11_lifecycle_stop_hold_passage_confirm_release(stack, run):
    s = stack
    e = dict(start_s=fresh(s))
    e['stop'] = stop_cycle(s)
    e['early_confirm'] = refused_for(s, .3, 'confirm before passage')
    e['beyond_150_to_passed_s'] = wait_passed(s)
    held(s, 3., 'no release without confirmation')
    e['release'] = confirm_and_release(s)
    assert not s.faults()
    assert s.bridge_state('yield') == 'ARMED' and s.bridge_state('watchdog') == 'ARMED'
    assert WATCHDOG_SOURCE not in s.sources()
    record(f'b11_lifecycle_run{run}', e)


def test_b11_v2x_loss_protective_hold(stack):
    s = stack
    e = dict(start_s=fresh(s))
    e['stop'] = stop_cycle(s)
    s.set_amb_speed(0.)
    s.bsm_on = False
    t0 = now()
    wait(lambda: (s.coordinator().get('srm_hold') or {}).get('active'), 4., 'protective SRM hold', s.describe)
    e['v2x_loss_to_hold_s'] = round(now() - t0, 3)
    e['v2x_loss_confirm'] = refused_for(s, 5., 'V2X loss')
    s.bsm_on = True
    s.set_amb_speed(15.)
    e['beyond_150_to_passed_s'] = wait_passed(s)
    e['release'] = confirm_and_release(s)
    record('b11_v2x_loss', e)


# ------------------------------------------------------------------------------------------- failures
def test_b11_coordinator_crash_watchdog_stops_through_its_bridge(stack):
    """T8 through the bridges: the watchdog stops via its own bridge. The coordinator's bridge faults on the vanished
    writer (pinned identity, D-i) and cannot serve the respawned coordinator, so (unlike H1b T8 on the direct gate)
    there is no adoption: the respawned coordinator faults, the watchdog stop stays latched (safe direction) and the
    hold needs the bench R1."""
    s = stack
    e = dict(start_s=fresh(s))
    e['stop'] = stop_cycle(s)
    s.set_amb_speed(0.)
    pid = s.launch_pid('emergency_yield')
    os.kill(pid, signal.SIGKILL)
    t0 = now()
    wait(lambda: WATCHDOG_SOURCE in s.sources(), 5., 'watchdog stop through its bridge', s.describe)
    e['kill_to_watchdog_source_s'] = round(now() - t0, 3)
    assert e['kill_to_watchdog_source_s'] <= T8_WATCHDOG_MAX_S, e
    assert SOURCE in s.sources() and s.speed() < T2_THRESHOLD
    wait(lambda: s.bridge_state('yield') == 'DISARMED-FAULT', 15., 'coordinator bridge faults on the lost client',
         s.describe)
    e['kill_to_yield_bridge_fault_s'] = round(now() - t0, 3)
    e['yield_bridge_fault'] = (s.status('bridge_yield') or {}).get('latched_fault')
    assert s.bridge_state('watchdog') == 'ARMED'
    wait(lambda: s.launch_pid('emergency_yield') not in (None, pid), 30., 'coordinator respawned', s.describe)
    e['kill_to_respawn_s'] = round(now() - t0, 2)
    t_resp = now()
    wait(lambda: s.coordinator().get('state') is not None and s.faults(), 20., 'respawned coordinator reports',
         s.describe)
    held(s, 10., 'after the respawn (no adoption through a faulted bridge)')
    e['respawn_to_first_fault_s'] = round(now() - 10. - t_resp, 2)
    assert WATCHDOG_SOURCE in s.sources() and SOURCE in s.sources(), 'a stop source was dropped after the respawn'
    e['after_respawn'] = snapshot(s)
    s.set_amb_speed(15.)
    wait(lambda: s.gap() > 150., 60., 'ambulance beyond 150 m ahead', s.describe)
    time.sleep(3.)
    e['respawned_coordinator_after_passage'] = dict(passed=s.coordinator().get('ambulance_has_passed'),
                                                    reason=s.coordinator().get('reason'))
    e['adopted_hold_confirm'] = refused_for(s, 3., 'F2: adopted hold')
    e['adopted_hold_after_confirm'] = snapshot(s)
    e['bench_r1'] = s.bench_r1()
    wait(lambda: s.sources() == [], 10., 'gate clear after bench R1', s.describe)
    e['after_r1'] = snapshot(s)
    record('b11_coordinator_crash', e)


@pytest.mark.parametrize('mode', ['freeze_R', 'kill_both_halves'])
def test_b11_coordinator_bridge_lost_before_stop_watchdog_still_stops(stack, mode):
    """The coordinator's bridge is unavailable when the stop is needed: its request is unanswered (freeze, or the
    SIGKILLed BRIDGE-R lingering in the graph, D-k) or has no server; the supervisor's independent bridge stops
    the plant. When the frozen BRIDGE-R resumes, it detects its stall and forwards nothing late."""
    s = stack
    e = dict(start_s=fresh(s))
    bridge = s.bridges['yield']
    wall0 = time.time()
    if mode == 'freeze_R':
        bridge.kill('R', signal.SIGSTOP)
    else:
        bridge.kill('R')
        bridge.kill('V')
    t0 = now()
    s.set_amb(-115., 15.)
    wait(lambda: s.gap() >= -100., 10., 'ambulance inside 100 m', s.describe)
    t_fault = wait(lambda: s.faults() and now(), 15., 'coordinator stop fault', s.describe)
    e['coordinator_faults'] = s.faults()
    t_wd = until(lambda: WATCHDOG_SOURCE in (s.sources() or []), 10., 'watchdog stop through its bridge', s.describe)
    e['fault_to_watchdog_source_s'] = round(t_wd - t_fault, 3)
    below = standstill_since(s, t_wd)
    e['watchdog_source_to_standstill_s'] = round(below - t_wd, 3)
    assert SOURCE not in s.sources(), 'the lost bridge delivered the coordinator stop'
    e['while_lost'] = snapshot(s)
    if mode == 'freeze_R':
        bridge.kill('R', signal.SIGCONT)
        wait(lambda: s.bridge_state('yield') == 'DISARMED-FAULT', 5., 'resumed BRIDGE-R detects its stall', s.describe)
        time.sleep(2.)
        e['resumed_bridge_fault'] = (s.status('bridge_yield') or {}).get('latched_fault')
    e['gate_calls_by_lost_bridge'] = [x for x in bridge.v_events('gate_call') if x['t'] >= wall0]
    assert not e['gate_calls_by_lost_bridge'], 'a late request reached the gate'
    assert SOURCE not in s.sources()
    e['after'] = snapshot(s)
    e['kill_or_freeze_to_fault_s'] = round(t_fault - t0, 3)
    s.set_amb_speed(15.)
    wait_passed(s, checks=False)
    time.sleep(1.)
    e['confirm_after_passage'] = refused_for(s, 2., 'latched fault after a lost bridge')
    e['bench_r1'] = s.bench_r1()
    wait(lambda: s.sources() == [], 10., 'gate clear after bench R1', s.describe)
    record(f'b11_coordinator_bridge_lost_{mode}', e)


@hazard('F10', 'supervisor bridge loss is invisible and release remains possible')
def test_b11_supervisor_bridge_lost_coordinator_still_stops(stack):
    """The other direction: with the supervisor's bridge gone, the coordinator still stops and holds through its
    own bridge. Recorded: whether the supervisor or the coordinator notices, and whether release is allowed.
    Safety property: the loss raises an alarm and release is refused while a required stop path is missing."""
    s = stack
    e = dict(start_s=fresh(s))
    bridge = s.bridges['watchdog']
    bridge.kill('R')
    bridge.kill('V')
    t0 = now()
    e['stop'] = stop_cycle(s)
    e['kill_to_stop_s'] = round(now() - t0, 3)
    e['while_held'] = snapshot(s)
    wait_passed(s, checks=False)
    time.sleep(2.)
    ok, msg = s.confirm()
    e['confirm'] = dict(success=ok, message=msg)
    if ok:
        wait(lambda: SOURCE not in s.sources(), 5., 'released', s.describe)
    e['after_confirm'] = snapshot(s)
    record('b11_supervisor_bridge_lost', e)
    assert e['while_held']['supervisor']['alarm'], 'F10: no alarm for the lost supervisor stop path'
    assert not ok, 'F10: release accepted with the supervisor stop path missing'


@hazard('F8', 'a gate restart removes the held stops and the simulated vehicle drives off')
def test_b11_gate_restart_while_held_abort(stack):
    """D-f: a gate restart is an abort. Both bridges disarm; the restarted gate holds no source and nothing can put
    the stop back until the bridges are restarted. RECORDED: the plant's actual motion.
    Safety property: the stop is retained (no motion) across the gate restart."""
    s = stack
    e = dict(start_s=fresh(s))
    e['stop'] = stop_cycle(s)
    s.set_amb_speed(0.)
    t0 = now()
    s.stop_gate()
    t_down = now()
    s.start_gate()
    wait(lambda: s.bridge_state('yield') == 'DISARMED-FAULT' and s.bridge_state('watchdog') == 'DISARMED-FAULT', 10.,
         'both bridges abort on the gate restart', s.describe)
    e['gate_stop_to_both_disarmed_s'] = round(now() - t0, 3)
    e['bridge_faults'] = {k: (s.status('bridge_' + k) or {}).get('latched_fault') for k in ('yield', 'watchdog')}
    t_up = wait(lambda: s.gate_hist and s.gate_hist[-1][0] > t_down and s.gate_hist[-1][2] == [] and now(), 30.,
                'restarted gate publishes an empty state', s.describe)
    e['motion_10s_after_gate_restart'] = motion_after(s, t_up, 10.)
    e['after_10s'] = snapshot(s)
    e['gate_sources_10s_after'] = s.sources()
    e['writer_reassert_reached_gate'] = SOURCE in (s.sources() or []) or WATCHDOG_SOURCE in (s.sources() or [])
    record('b11_gate_restart', e)
    assert e['motion_10s_after_gate_restart'].get('max_speed_mps', 0.) <= MOTION_MPS, \
        f"F8: unintended motion after the gate restart {e['motion_10s_after_gate_restart']}"


# ------------------------------------------------------------------------------------------- residual risk A
@pytest.mark.parametrize('freeze', ['long_3s', pytest.param('short_0.3s', marks=hazard(
    'F11', 'a release delayed in the gate is applied after the writer reported it unknown; the vehicle moves'))])
def test_b11_residual_risk_a_release_accepted_by_transport_applied_after_bridge_failure(stack, freeze):
    """A: the operator confirms; the coordinator's release is forwarded and taken by the (frozen) gate's transport;
    then BRIDGE-V dies. The writer never gets an answer (release outcome unknown). When the gate resumes it applies
    the queued release. long_3s: the gate resumes after the writer's 1 s deadline (the supervisor has reacted);
    short_0.3s: it resumes before. RECORDED: gate state, gate output, plant motion, writer and supervisor state.
    Safety property: no motion once the release outcome is unknown. long_3s holding it is a timing outcome of this
    one offset, not a guarantee (see the F11 campaign)."""
    s = stack
    e = dict(start_s=fresh(s))
    e['stop'] = stop_cycle(s)
    wait_passed(s)
    bridge = s.bridges['yield']
    wall0 = time.time()
    os.kill(s.gate.pid, signal.SIGSTOP)
    try:
        t_confirm = now()
        ok, msg = s.confirm()
        e['confirm'] = dict(success=ok, message=msg)
        assert ok, msg
        call = wait(lambda: next((x for x in bridge.v_events('gate_call') if x['t'] >= wall0 and not x['stop']), None),
                    3., 'release forwarded to the frozen gate', s.describe)
        e['release_forwarded_after_confirm_s'] = round(call['t'] - wall0, 3)
        bridge.kill('V')
        t_kill = now()
        if freeze == 'long_3s':
            wait(lambda: 'release_response_timeout' in s.faults(), 3., 'writer release_response_timeout', s.describe)
            e['confirm_to_release_timeout_s'] = round(now() - t_confirm, 3)
            wait(lambda: s.bridge_state('yield') != 'ARMED', 5., 'coordinator bridge gone or disarmed', s.describe)
            time.sleep(2.)
        else:
            time.sleep(max(0., .3 - (time.time() - call['t'])))
        e['bridge_exit'] = [ln for ln in bridge.text().splitlines() if 'FAIL CLOSED' in ln or 'DISARMED' in ln][-2:]
        e['while_gate_frozen'] = snapshot(s)
    finally:
        os.kill(s.gate.pid, signal.SIGCONT)
    t_resume = now()
    e['kill_to_gate_resume_s'] = round(t_resume - t_kill, 3)
    e['forward_to_gate_resume_s'] = round(time.time() - call['t'], 3)
    t_applied = until(lambda: SOURCE not in (s.sources() or []), 10., 'gate applies the queued release', s.describe)
    e['gate_resume_to_release_applied_s'] = round(t_applied - t_resume, 3)
    t_wd = wait(lambda: first_listing(s, WATCHDOG_SOURCE, t_confirm), 6., 'watchdog stop in gate', s.describe)
    e['release_applied_to_watchdog_listed_s'] = round(t_wd - t_applied, 3)
    e['motion_15s_after_resume'] = motion_after(s, t_resume, 15.)
    e['after_15s'] = snapshot(s)
    e['watchdog_restopped'] = WATCHDOG_SOURCE in (s.sources() or [])
    wait(lambda: 'release_response_timeout' in s.faults(), 3., 'writer release_response_timeout', s.describe)
    record(f'b11_residual_risk_a_{freeze}', e)
    assert e['watchdog_restopped'], 'nothing re-stopped the plant after the late release'
    assert e['motion_15s_after_resume'].get('max_speed_mps', 0.) <= MOTION_MPS, \
        f"F11: unintended motion after the late release {e['motion_15s_after_resume']}"


# ------------------------------------------------------------------------------------------- residual risk B
def test_b11_residual_risk_b_relay_lost_while_held(stack):
    """B (held): the S2 relay dies while the stop is held. Both bridges disarm at once; the gate keeps its flags.
    RECORDED: plant, writer, supervisor; release refused; recovery requirements."""
    s = stack
    e = dict(start_s=fresh(s))
    e['stop'] = stop_cycle(s)
    s.set_amb_speed(0.)
    t0 = now()
    s.relay.stop()
    wait(lambda: s.bridge_state('yield') == 'DISARMED-FAULT' and s.bridge_state('watchdog') == 'DISARMED-FAULT', 10.,
         'both bridges disarm on relay loss', s.describe)
    e['relay_stop_to_both_disarmed_s'] = round(now() - t0, 3)
    e['bridge_faults'] = {k: (s.status('bridge_' + k) or {}).get('latched_fault') for k in ('yield', 'watchdog')}
    e['motion_10s'] = motion_after(s, t0, 10.)
    e['after_10s'] = snapshot(s)
    s.set_amb_speed(15.)
    time.sleep(15.)
    ok, msg = s.confirm()
    e['confirm_after_ambulance_gone'] = dict(success=ok, message=msg)
    e['after_confirm'] = snapshot(s)
    assert SOURCE in s.sources(), 'stop flag lost although the gate ran throughout'
    assert ok is not True
    record('b11_residual_risk_b_held', e)
    restore_relay(s, e)


@hazard('F9', 'relay loss before an encounter disables both stop paths without a supervisor alarm')
def test_b11_residual_risk_b_relay_lost_before_stop(stack):
    """B (before any stop): the S2 relay dies, then the ambulance approaches. Neither stop path exists.
    RECORDED: whether anything stops the plant, what the coordinator and supervisor report.
    Safety property: the loss of both stop paths raises a supervisor alarm (an alarm alone does not stop the
    vehicle; the encounter itself is not stopped in either case)."""
    s = stack
    e = dict(start_s=fresh(s))
    t0 = now()
    s.relay.stop()
    wait(lambda: s.bridge_state('yield') == 'DISARMED-FAULT' and s.bridge_state('watchdog') == 'DISARMED-FAULT', 10.,
         'both bridges disarm on relay loss', s.describe)
    e['relay_stop_to_both_disarmed_s'] = round(now() - t0, 3)
    x0 = s.ego_x()
    s.set_amb(-115., 15.)
    t_amb = now()
    e['motion_20s_while_ambulance_passes'] = motion_after(s, t_amb, 20.)
    e['gate_sources_during'] = sorted({tuple(h[2]) for h in s.gate_hist if h[0] >= t_amb}, key=len)
    e['after_20s'] = snapshot(s)
    e['ego_x_start_end'] = (x0, s.ego_x())
    e['coordinator_status_age_note'] = 'coordinator lost all mirrored context (ego, route, trajectory, is_stopped)'
    record('b11_residual_risk_b_before_stop', e)
    assert not (s.sources() or []), 'a stop reached the gate without any bridge'
    restore_relay(s, e)
    assert e['after_20s']['supervisor']['alarm'], 'F9: no supervisor alarm with both stop paths lost'


def restore_relay(s, e):
    """Recovery: the relay restarts only with an empty replica domain, so every replica-domain participant (the
    harness observer included) is stopped first; then the coordinator, supervisor and bridges start fresh."""
    s.stop_launch()
    s.stop_bridges()
    s.rdom.close()
    s.rdom = None
    time.sleep(3.)
    t0 = now()
    s.start_relay()
    s.open_replica_observer()
    e['relay_restart_s'] = round(now() - t0, 2)
