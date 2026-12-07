import os
import sys
import threading

sys.path.insert(0, os.path.dirname(__file__))
from fakes import Clock, FakeShell, ScriptMonitor, make_snap  # noqa: E402

from ev_test_tools import commands as C  # noqa: E402
from ev_test_tools.runner import Runner  # noqa: E402


class SpawnClockShell(FakeShell):
    """Records when each background command was spawned (fake time)."""

    def __init__(self, clock, **kw):
        super().__init__(clock, **kw)
        self.t = {}

    def spawn(self, cmd, on_line):
        kind = 'waitdist' if 'waitdist' in cmd else 'confirm' if cmd.startswith('until') else 'goal'
        self.t.setdefault(kind, self.clock())
        return super().spawn(cmd, on_line)


def make(script_fn, durations=None, fail=()):
    clock = Clock()
    shell = SpawnClockShell(clock, durations=durations, fail=fail)
    mon = ScriptMonitor(clock, lambda t: script_fn(t - shell.t['goal'] if 'goal' in shell.t else None))
    return Runner(mon, shell=shell, clock=clock, sleep=clock.sleep), shell


def scenario_a(stop_tau=14.8):
    def script(r):
        if r is None or r < 0:
            return make_snap()
        if r < 10:
            return make_snap(cls='BEHIND_APPROACHING', tau=25 - r, hb_mode='approaching', fb=dict(gap_m=300 - 20 * r),
                             goal_active=True)
        if r < 20:
            return make_snap(state='STOPPING', cls='BEHIND_APPROACHING', tau=stop_tau - 0.1 * (r - 10),
                             hb_mode='stopping', ego_v=max(0.0, 10 - (r - 10)), fb=dict(gap_m=100.0), limit=0.0,
                             goal_active=True)
        if r < 40:
            return make_snap(state='WAITING_FOR_AMBULANCE', cls='BEHIND_APPROACHING', tau=2.0, hb_mode='waiting',
                             ego_v=0.0, fb=dict(gap_m=30.0, distance_m=30.0), limit=0.0, goal_active=True)
        if r < 46:
            return make_snap(state='WAITING_FOR_AMBULANCE', cls='AHEAD_MOVING', hb_mode='hold', ego_v=0.0,
                             fb=dict(gap_m=-200.0, passed=True), limit=0.0, goal_active=True)
        if r < 48:
            return make_snap(state='RESUMING', cls='AHEAD_MOVING', ego_v=1.0, fb=dict(gap_m=-300.0, passed=True),
                             goal_active=True)
        return make_snap(cls='AHEAD_MOVING' if r < 60 else None, ego_v=8.0, goal_active=r < 60)
    return script


def test_scenario_a_runs_the_manual_commands_in_order_and_passes():
    r, shell = make(scenario_a(), durations=dict(waitdist=5, confirm=45, goal=60))
    assert r.scenario_run('a') == 'PASS'
    assert shell.cmds[:5] == [C.STOP, C.RESET_LATERAL, C.INIT, C.CLEAR, C.ROUTE]
    assert shell.cmds[5] == C.ENGAGE
    assert shell.spawned == [C.waitdist(80), C.GOAL_A, C.CONFIRM_LOOP]
    assert r.results['a'] == 'PASS' and r.step == 'done'
    lines = '\n'.join(r.details['a'])
    assert 'IDLE > STOPPING > WAITING_FOR_AMBULANCE > RESUMING > IDLE' in lines
    assert '[PASS] STOPPING no later than tau 13 s  (tau 14.8 s at STOPPING)' in lines


def test_scenario_a_late_stop_fails():
    r, _ = make(scenario_a(stop_tau=11.5), durations=dict(waitdist=5, confirm=45, goal=60))
    assert r.scenario_run('a') == 'FAIL'
    assert any('[FAIL] STOPPING no later than tau 13 s' in ln for ln in r.details['a'])


def test_failed_reset_aborts_without_goal():
    r, shell = make(scenario_a(), fail=('set_route_points',))
    assert r.scenario_run('a') == 'ABORTED'
    assert not shell.spawned


def test_lock_refuses_scenarios_and_actions_without_commands():
    clock = Clock()
    shell = FakeShell(clock)
    r = Runner(ScriptMonitor(clock, lambda t: make_snap(lock=(False, 'planning simulator not running'))),
               shell=shell, clock=clock, sleep=clock.sleep)
    ok, msg = r.request_scenario('a')
    assert not ok and 'SAFETY LOCK' in msg
    for action in ('reset', 'engage', 'confirm_resume', 'release_yield', 'watchdog_recovery'):
        ok, msg = r.request(action, scenario_ok=True)
        assert not ok and 'SAFETY LOCK' in msg
    ok, _ = r.request_run_all()
    assert not ok and shell.cmds == [] and shell.spawned == []


def test_lock_lost_during_a_scenario_stops_it():
    def script(rel):
        if rel is not None and rel > 3:
            return make_snap(lock=(False, 'yield node not running'))
        return make_snap(cls='BEHIND_APPROACHING', tau=25.0, goal_active=rel is not None)
    clock = Clock()
    shell = SpawnClockShell(clock, durations=dict(waitdist=1, goal=100))
    mon = ScriptMonitor(clock, lambda t: script(t - shell.t['goal'] if 'goal' in shell.t else None))
    r = Runner(mon, shell=shell, clock=clock, sleep=clock.sleep)
    assert r.scenario_run('b') == 'STOPPED'


def test_stop_interrupts_the_goal():
    clock = Clock()
    shell = SpawnClockShell(clock, durations=dict(waitdist=1, goal=1000))
    procs = []
    orig = shell.spawn

    def spawn(cmd, on_line):
        p = orig(cmd, on_line)
        procs.append(p)
        if 'send_goal' in cmd:
            threading.Timer(0, r.request_stop).run()
        return p
    shell.spawn = spawn
    r = Runner(ScriptMonitor(clock, lambda t: make_snap()), shell=shell, clock=clock, sleep=clock.sleep)
    assert r.scenario_run('b') == 'STOPPED'
    assert procs[-1].interrupted


def test_g_kills_during_approaching_and_judges_the_watchdog():
    def script(rel):
        if rel is None or rel < 0:
            return make_snap()
        if rel < 5:
            return make_snap(cls='BEHIND_APPROACHING', tau=25 - rel, hb_mode='approaching', goal_active=True)
        k = rel - 4.0    # kill happens at tau <= 21 -> rel 4.0
        if k < 0.4:
            return make_snap(cls='BEHIND_APPROACHING', tau=20.0, hb_mode='approaching', hb_age=k + 1,
                             goal_active=True)
        if k < 13:
            return make_snap(cls='BEHIND_APPROACHING', tau=15.0, hb_age=k + 1, alarm=True, ego_v=max(0, 10 - k),
                             lock=(False, 'yield node not running'),
                             stopped=('cuip_v2x_emergency_yield_watchdog',), goal_active=True)
        return make_snap(state='STOPPING', hb_mode='stopping', hb_pid=200, adopted=True, ego_v=0.0,
                         stopped=('cuip_v2x_emergency_yield',), goal_active=rel < 40)
    r, shell = make(script, durations=dict(waitdist=1, goal=40))
    verdict = r.scenario_run('g')
    assert C.KILL9 in shell.cmds and C.CONFIRM_LOOP not in shell.spawned
    lines = '\n'.join(r.details['g'])
    assert '[PASS] alarm within 1 s' in lines and '[PASS] respawn not earlier than 12 s' in lines
    assert '[PASS] watchdog stop adopted' in lines and '[PASS] gate stop handed over to the node' in lines
    assert verdict == 'PASS'


def test_run_all_f2_auto_releases_after_8_s_hold():
    def script(rel):
        if rel is None or rel < 0:
            return make_snap()
        if rel < 5:
            return make_snap(cls='ON_SCENE', mo_state='APPROACH', ego_v=5.0, goal_active=True)
        return make_snap(cls='ON_SCENE', mo_state='HOLD_CLEARANCE', ego_v=0.0, goal_active=True)
    r, shell = make(script, durations=dict(goal=20))
    r.scenario_run('f2', auto_release=True)
    assert C.RELEASE in shell.cmds
    assert shell.cmds.index(C.RELEASE) > shell.cmds.index(C.ENGAGE)


def test_watchdog_recovery_sequence():
    clock = Clock()
    shell = FakeShell(clock)
    state = dict(pid=100)

    def script(t):
        if C.RESTART_NODE in shell.cmds and t > 20:
            state['pid'] = 300
        return make_snap(hb_pid=state['pid'], hb_mode='stopping' if state['pid'] == 300 else 'stopping')
    r = Runner(ScriptMonitor(clock, script), shell=shell, clock=clock, sleep=clock.sleep)
    r.do_watchdog_recovery()
    assert shell.cmds == [C.STOP, C.RESET_STOP, C.RESTART_NODE, C.ENGAGE]


def test_recovery_refuses_to_engage_with_our_zero_limit():
    clock = Clock()
    shell = FakeShell(clock)

    def script(t):
        pid = 300 if C.RESTART_NODE in shell.cmds else 100
        return make_snap(hb_pid=pid, maxv=dict(v=0.0, sender='cuip_v2x_emergency_yield'))
    r = Runner(ScriptMonitor(clock, script), shell=shell, clock=clock, sleep=clock.sleep)
    try:
        r.do_watchdog_recovery()
        raise AssertionError('should refuse')
    except RuntimeError as exc:
        assert 'not re-engaging' in str(exc)
    assert C.ENGAGE not in shell.cmds


def test_terminal_scripts_and_refusals():
    clock = Clock()
    shell = FakeShell(clock)
    graph = dict(sim=False, vehicle=[], autoware=False, generator=False, yield_pid=None)
    r = Runner(ScriptMonitor(clock, lambda t: make_snap(graph=graph, lock=(False, 'no sim'))),
               shell=shell, clock=clock, sleep=clock.sleep)
    r.do_start_sim()
    title, script = shell.terminals[0]
    assert title == 'T1 sim' and C.T1 in script and 'echo $$ > /tmp/none/t1.pgid' in script
    assert all(line in script for line in C.SOURCE_LINES) and C.ADAPI_OVERLAY not in script
    for fn in (r.do_start_yield, r.do_start_generator):
        try:
            fn()
            raise AssertionError('should refuse without the sim')
        except RuntimeError as exc:
            assert 'start the planning simulator first' in str(exc)
    graph.update(vehicle=['/pacmod'])
    try:
        r.do_start_sim()
        raise AssertionError('should refuse with vehicle nodes')
    except RuntimeError as exc:
        assert 'vehicle' in str(exc)


def test_adapi_overlay_goes_after_line_2():
    clock = Clock()
    shell = FakeShell(clock)
    graph = dict(sim=False, vehicle=[], autoware=False)
    r = Runner(ScriptMonitor(clock, lambda t: make_snap(graph=graph)), shell=shell, clock=clock, sleep=clock.sleep)
    r.adapi_overlay = True
    r.do_start_sim()
    script = shell.terminals[0][1]
    assert script.index(C.SOURCE_LINES[1]) < script.index(C.ADAPI_OVERLAY) < script.index(C.SOURCE_LINES[2])


def test_leftovers_skip_backend_panel_and_sim_when_keeping_the_sim():
    clock = Clock()
    shell = FakeShell(clock)
    shell.ps_out = '\n'.join([
        '1 /usr/bin/python3 /home/gazi/fake_srm_ws/install/ev_test_tools/lib/ev_test_tools/ev_test_runner',
        '500 /opt/ros/humble/lib/rclcpp_components/component_container_mt',
        '501 rviz2 -d x.rviz',
        '502 python3 /i/lib/cuip_v2x_emergency_yield/emergency_yield --ros-args',
        '503 python3 /i/lib/fake_srm_generator/fake_srm_action_server'])
    r = Runner(ScriptMonitor(clock, lambda t: make_snap()), shell=shell, clock=clock, sleep=clock.sleep)
    left = r.find_leftovers(include_sim=False)
    assert [int(x.split()[0]) for x in left] == [502, 503]
    left = r.find_leftovers(include_sim=True)
    assert [int(x.split()[0]) for x in left] == [500, 501, 502, 503]


def test_shutdown_keeps_the_sim_and_never_kills():
    clock = Clock()
    shell = FakeShell(clock)
    shell.ps_out = '502 python3 /i/lib/cuip_v2x_emergency_yield/emergency_yield'
    r = Runner(ScriptMonitor(clock, lambda t: make_snap()), shell=shell, clock=clock, sleep=clock.sleep)
    r._shutdown(include_sim=False)
    assert C.STOP in shell.cmds and C.DAEMON_STOP not in shell.cmds and C.BACK_TO_BRANCH not in shell.cmds
    assert shell.killed == [] and r.leftovers and '502' in r.leftovers[0]
    r._shutdown(include_sim=True)
    assert C.DAEMON_STOP in shell.cmds and C.BACK_TO_BRANCH in shell.cmds


def test_status_payload():
    r, _ = make(scenario_a(), durations=dict(waitdist=5, confirm=45, goal=60))
    r.scenario_run('a')
    st = r.status()
    assert st['scenario'] == 'a' and st['verdict'] == 'PASS' and st['results'] == {'a': 'PASS'}
    assert st['log'] and st['log_seq'] >= len(st['log'])
