"""Test doubles for the ev_test_runner logic: snapshots, a scripted shell, a fake clock."""
from ev_test_tools.monitor import build_snapshot


def make_snap(state='IDLE', tau=None, cls=None, hb_mode='idle', hb_pid=100, hb_age=0.1, ego_v=10.0, fb=None,
              mo_state='IDLE', clearance=None, limit=None, alarm=False, mrm='NORMAL', lateral=0.0, stopped=(),
              lock=(True, 'sim + sim profile verified'), goal_active=False, graph=None, adopted=False,
              auto_ok=True, opmode='AUTONOMOUS', d_lat=0.0, maxv=None,
              native_state=None, yield_mode='IN_LANE', shoulder_id=2011728, srm_hold=None, actual_lateral=0.):
    track = dict(station=19, cls=cls, tau_s=tau, d_lat_m=d_lat, response='emergency', flags=[], inputs={}) \
        if cls else None
    status = dict(state=state, reason='r', ev_classifier=dict(ego_lateral_offset_m=actual_lateral,
        enabled=True, move_over=dict(enabled=True, state=mo_state, scene=dict(clearance_m=clearance, gap_m=20.0)),
        tracks=[track] if track else [], focus_station=19 if track else None, velocity_limit_mps=limit,
        trigger_time_in_lane_s=15.0, trigger_time_oncoming_s=15.0),
        yield_mode=dict(enabled=True, mode=yield_mode, reason='fixture', text='IN-LANE: fixture',
                        shoulder_id=shoulder_id, shoulder_ahead_m=62.0, native_state=native_state),
        srm_hold=srm_hold or dict(active=False, case=''))
    d = dict(status=status, hb=dict(mode=hb_mode, pid=hb_pid, watchdog_stop_adopted=adopted),
             sup=dict(alarm=alarm, level='ERROR' if alarm else 'OK', message='m'), mrm=dict(state=mrm),
             odom=dict(v=ego_v, x=0.0, y=0.0), opmode=dict(mode=opmode, auto_ok=auto_ok),
             stopped=dict(data=bool(stopped), sources=list(stopped)), lateral=lateral, maxv=maxv,
             goal_status=[2] if goal_active else [])
    ages = dict(status=0.1, hb=hb_age, fb=0.1 if fb else None, bsm=None, srm=None, bpp=None)
    if fb:
        d['fb'] = dict(dict(gap_m=100.0, distance_m=100.0, passed=False, ambulance_speed_mps=15.0,
                            ego_speed_mps=ego_v, time_to_reach_s=5.0, ambulance_x=1.0, ambulance_y=2.0,
                            ambulance_heading_deg=90.0, srm_count=1), **fb)
    g = graph if graph is not None else dict(sim=True, map=True, generator=True, bpp=True, vehicle=[],
                                             yield_pid=123, yield_params=['/x/sim_ev_classifier.yaml'])
    return build_snapshot(d, ages, dict(bsm=0.0, srm=0.0), g, lock)


class Clock:
    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t

    def sleep(self, dt):
        self.t += dt


class FakeProc:
    def __init__(self, clock, duration, rc=0):
        self.clock, self.end, self.rc = clock, clock() + duration, rc
        self.interrupted = False
        self.pid = 4242

    def poll(self):
        return self.rc if (self.interrupted or self.clock() >= self.end) else None

    def interrupt(self):
        self.interrupted = True


class FakeShell:
    """Answers every service call with success=True unless listed in ``fail``."""

    def __init__(self, clock, durations=None, fail=()):
        self.clock = clock
        self.cmds, self.spawned, self.terminals, self.killed = [], [], [], []
        self.durations = durations or {}
        self.fail = fail

    def run(self, cmd, timeout):
        self.cmds.append(cmd)
        if any(f in cmd for f in self.fail):
            return 0, 'response: success=False'
        if 'reset_stop' in cmd:
            return 0, '{"success": true, "coordinator_inhibited": true, "sources_after": []}'
        if cmd.startswith('ps -eo'):
            return 0, getattr(self, 'ps_out', '')
        return 0, 'response: status=ResponseStatus(success=True, code=0)'

    def spawn(self, cmd, on_line):
        self.spawned.append(cmd)
        kind = 'waitdist' if 'waitdist' in cmd else 'confirm' if cmd.startswith('until') else 'goal'
        return FakeProc(self.clock, self.durations.get(kind, 5.0))

    def terminal(self, title, script):
        self.terminals.append((title, script))

    def pidfile(self, key):
        return f'/tmp/none/{key}.pgid'

    def term_pgid(self, key):
        return None

    def session_pids(self, sid, children_only=True):
        return []

    def signal_group(self, pg, sig):
        pass

    def kill(self, pid, sig=9):
        self.killed.append(pid)
        return True

    def remove_pidfile(self, key):
        pass

    def ancestors(self):
        return {1}


class ScriptMonitor:
    """snapshot() = script(t) (t from the fake clock); current_lock() = the snapshot's lock."""

    def __init__(self, clock, script):
        self.clock, self.script = clock, script

    def snapshot(self):
        return self.script(self.clock())

    def current_lock(self):
        return self.snapshot()['lock']
