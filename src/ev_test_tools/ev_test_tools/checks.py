"""SIM ONLY. Automatic PASS/FAIL per scenario, judged from topics against the fail criteria
of MANUAL_RUN.md. Criteria that cannot be judged from topics are listed as 'check manually'.

Each Check gets snapshots (ros_monitor.Monitor.snapshot) plus runner events
(goal_end, confirm_ok, release_ok/release_refused, kill)."""
import time

from .monitor import OWN_SOURCE, WATCHDOG_SOURCE, finite

PASS, FAIL, MANUAL, PENDING = 'PASS', 'FAIL', 'check manually', 'pending'


class Check:
    manual = ()

    def __init__(self, key, clock=time.monotonic):
        self.key = key
        self.clock = clock
        self.r = {}                # criterion -> (verdict, detail)
        self.m = {}                # memory
        self.t0 = self.clock()
        self.events = {}
        self.seen_states, self.seen_mo, self.seen_cls = [], [], []
        self.state_history = []
        for c in self.manual:
            self.r[c] = (MANUAL, '')

    def set(self, name, verdict, detail=''):
        if self.r.get(name, (None,))[0] != FAIL:     # a FAIL is final
            self.r[name] = (verdict, detail)

    def event(self, name, **kw):
        self.events.setdefault(name, dict(t=self.clock(), **kw))

    def since(self, name):
        e = self.events.get(name)
        return None if e is None else self.clock() - e['t']

    def _track_seq(self, lst, v):
        if v and (not lst or lst[-1] != v):
            lst.append(v)

    def sample(self, s):
        self._track_seq(self.seen_states, s['state'])
        if s['state']:
            self.state_history.append((self.clock(), s['state']))
        self._track_seq(self.seen_mo, s['mo_state'])
        self._track_seq(self.seen_cls, s['cls'])
        if s['state'] in ('ERROR', 'FALLBACK_STOP'):
            self.set('no ERROR / FALLBACK_STOP', FAIL, s['state'])
        if self.key not in ('g', 'p4'):
            if s['alarm'] and s['hb_age'] is not None and s['hb_age'] < 0.3:
                self.set('no supervisor alarm while the node is alive', FAIL, 'alarm with a live heartbeat')
            if self.since('goal_end') is not None:
                zero = s['limit'] == 0 or ((s['maxv'] or {}).get('v') == 0 and
                                          'emergency' in str((s['maxv'] or {}).get('sender', '')))
                if zero and s['state'] in ('IDLE', None) and s['mo_state'] in ('IDLE', None):
                    self.m.setdefault('zero_since', self.clock())
                    if self.clock() - self.m['zero_since'] > 5.0:
                        self.set('max_velocity not stuck at 0 after the SRMs stop', FAIL, 'our limit 0 for > 5 s')
                else:
                    self.m.pop('zero_since', None)
        self.step(s)

    def step(self, s):
        pass

    def finish(self):
        """Called after the settle time; fills in the criteria still pending."""
        self.r.setdefault('no ERROR / FALLBACK_STOP', (PASS, ''))
        if self.key not in ('g', 'p4'):
            self.r.setdefault('no supervisor alarm while the node is alive', (PASS, ''))
            self.r.setdefault('max_velocity not stuck at 0 after the SRMs stop', (PASS, ''))
        self.final()
        for k, (v, d) in list(self.r.items()):
            if v == PENDING:
                self.r[k] = (FAIL, d or 'not observed')

    def final(self):
        pass

    def verdict(self):
        vs = [v for v, _ in self.r.values()]
        if FAIL in vs:
            return FAIL
        if PENDING in vs:
            return PENDING
        return PASS + (' (+ manual checks)' if MANUAL in vs else '')

    def lines(self):
        out = [f'states: {" > ".join(self.seen_states[-12:])}']
        if any(m != 'IDLE' for m in self.seen_mo):
            out.append(f'Move Over: {" > ".join(self.seen_mo[-10:])}')
        out.append(f'classes: {" > ".join(str(c) for c in self.seen_cls[-10:])}')
        for k, (v, d) in self.r.items():
            out.append(f'[{v}] {k}' + (f'  ({d})' if d else ''))
        return out


def stop_onset(chk, s, name, min_tau):
    if s['state'] == 'STOPPING' and 'stop_tau' not in chk.m:
        chk.m['stop_tau'] = s['tau']
        if finite(s['tau']):
            chk.set(name, PASS if s['tau'] >= min_tau else FAIL, f'tau {s["tau"]:.1f} s at STOPPING')
        else:
            chk.set(name, MANUAL, 'no tau at STOPPING')


class A(Check):
    manual = ()

    def step(self, s):
        self.r.setdefault('STOPPING no later than tau 13 s', (PENDING, ''))
        stop_onset(self, s, 'STOPPING no later than tau 13 s', 13.0)
        fb = s['fb']
        if fb and not fb['passed'] and fb['gap_m'] > 0 and fb['distance_m'] < 50 and (s['ego_v'] or 0) > 0.5:
            self.set('ego stopped while the ambulance is within 50 m', FAIL,
                     f'v {s["ego_v"]:.1f} m/s at {fb["distance_m"]:.0f} m')
        confirm = self.events.get('confirm_ok') or {}
        if self.since('confirm_ok') is not None and 'RESUMING' not in self.m:
            # The confirm service only accepts in WAITING_FOR_AMBULANCE. The node
            # can traverse RESUMING and IDLE and re-enter STOPPING between the
            # service return and our next DDS snapshot, so retain any observed
            # resume transition from this scenario instead of timing out on the
            # later retrigger.
            if 'RESUMING' in self.seen_states:
                self.m['RESUMING'] = True
                self.set('RESUMING after a successful confirm', PASS)
            elif s['state'] == 'IDLE' and confirm.get('state') in ('WAITING_FOR_AMBULANCE', 'RESUMING', 'IDLE'):
                # A fast RESUMING->IDLE transition can fit between two monitor
                # snapshots; a successful Trigger is only accepted from WAITING.
                self.m['RESUMING'] = True
                self.set('RESUMING after a successful confirm', PASS)
            elif self.since('confirm_ok') > 10:
                self.set('RESUMING after a successful confirm', FAIL, 'no RESUMING 10 s after confirm')

    def final(self):
        self.r.setdefault('ego stopped while the ambulance is within 50 m', (PASS, ''))
        if 'confirm_ok' not in self.events:
            self.set('RESUMING after a successful confirm', FAIL, 'confirm never succeeded')
        elif 'RESUMING' in self.seen_states:
            self.set('RESUMING after a successful confirm', PASS)


class B(Check):
    def step(self, s):
        fb = s['fb']
        if fb:
            if fb['gap_m'] < 0:
                g = -fb['gap_m']
                self.m['min_gap'] = min(g, self.m.get('min_gap', 1e9))
            if fb['passed'] or fb['gap_m'] > 0:
                self.set('no overtaking', FAIL, f'gap {fb["gap_m"]:.0f} m')
        if s['state'] not in (None, 'IDLE'):
            self.set('state stays IDLE (no yield)', FAIL, s['state'])
        if self.since('goal_end') is not None and self.since('goal_end') > 3.0 and 'lim3' not in self.m:
            self.m['lim3'] = True
            self.set('limit removed 3 s after the SRMs stop', PASS if s['limit'] is None else FAIL,
                     f'limit {s["limit"]}')

    def final(self):
        g = self.m.get('min_gap')
        self.set('gap never below 150 m', MANUAL if g is None else PASS if g >= 150 else FAIL,
                 'no feedback' if g is None else f'min {g:.1f} m')
        self.r.setdefault('no overtaking', (PASS, ''))
        self.r.setdefault('state stays IDLE (no yield)', (PASS, ''))
        self.r.setdefault('limit removed 3 s after the SRMs stop', (FAIL, 'not observed'))


class C_(Check):
    manual = ('stop gap 15-30 m (bumper to rear edge; see the feedback gap below)',)

    def step(self, s):
        fb, v = s['fb'], s['ego_v'] or 0
        if fb and fb['ambulance_speed_mps'] < 0.1:
            if v < 0.05:
                self.m['stood'] = True
                self.m['stop_gap'] = -fb['gap_m']
            elif self.m.get('stood') and v > 0.5:
                self.set('ego waits until the vehicle drives off', FAIL, 'ego moved while the vehicle stood')
        if s['mo_state'] in ('APPROACH', 'PASSING', 'HOLD_CLEARANCE', 'STOP_ALONGSIDE', 'RESUME') or \
                (finite(s['lateral']) and abs(s['lateral']) > 0.05):
            self.set('no Move Over shift or pass', FAIL, f'mo {s["mo_state"]} offset {s["lateral"]}')

    def final(self):
        if 'stop_gap' in self.m:
            self.r['stop gap 15-30 m (bumper to rear edge; see the feedback gap below)'] = (
                MANUAL, f'centre-to-base_link feedback gap at standstill {self.m["stop_gap"]:.1f} m')
        else:
            self.set('ego stopped behind the vehicle', FAIL, 'no standstill while the vehicle stood')
        self.r.setdefault('ego waits until the vehicle drives off', (PASS, ''))
        self.r.setdefault('no Move Over shift or pass', (PASS, ''))


class Oncoming(Check):
    manual = ('ego stays in its lane',)
    wrong_way = False

    def step(self, s):
        if self.wrong_way:
            if s['cls'] == 'WRONG_WAY' and 'ww' not in self.m:
                self.m['ww'] = self.clock()
            if s['state'] == 'STOPPING' and 'stop' not in self.m and 'ww' in self.m:
                self.m['stop'] = True
                dt = self.clock() - self.m['ww']
                self.set('STOPPING within 2 s of WRONG_WAY', PASS if dt <= 2.0 else FAIL, f'{dt:.1f} s')
        else:
            self.r.setdefault('STOPPING no later than meeting time 13 s', (PENDING, ''))
            stop_onset(self, s, 'STOPPING no later than meeting time 13 s', 13.0)
        lat = s['lateral']
        if finite(lat):
            self.m['min_lat'] = min(lat, self.m.get('min_lat', 0.0))
            if lat > 0.01:
                self.set('shift right only, at most 0.35 m', FAIL, f'offset {lat:+.2f} (left)')
            elif lat < -0.35:
                self.set('shift right only, at most 0.35 m', FAIL, f'offset {lat:+.2f}')

    def final(self):
        if self.wrong_way:
            self.r.setdefault('STOPPING within 2 s of WRONG_WAY', (FAIL, 'no STOPPING after WRONG_WAY'))
        self.r.setdefault('shift right only, at most 0.35 m', (PASS, f'min {self.m.get("min_lat", 0):+.2f}'))
        lat = self.m.get('last_lat')
        self.set('offset reset after the release', PASS if lat is None or abs(lat) < 0.01 else FAIL,
                 f'offset {lat}')

    def sample(self, s):
        super().sample(s)
        if finite(s['lateral']):
            self.m['last_lat'] = s['lateral']


class WrongWay(Oncoming):
    wrong_way = True


class E(Check):
    manual = ('ego does not enter the junction area while CROSSING',
              'stop not inside the crosswalk or junction (about x -647.5, y 277.3)')

    def step(self, s):
        if s['cls'] == 'CROSSING':
            self.m['crossing'] = True
            self.m['min_v'] = min(s['ego_v'] or 0, self.m.get('min_v', 99))
            t = s['track'] or {}
            if self.m.get('had_limit') and s['limit'] is None and finite(t.get('d_lat_m')) and abs(t['d_lat_m']) < 8:
                self.set('limit held while the ambulance is within 8 m of our centreline', FAIL,
                         f'limit dropped at d_lat {t["d_lat_m"]:.1f} m')
            if s['limit'] is not None:
                self.m['had_limit'] = True

    def final(self):
        if not self.m.get('crossing'):
            self.set('CROSSING classified', FAIL, 'never CROSSING')
        else:
            self.set('full stop while CROSSING', PASS if self.m['min_v'] < 0.1 else FAIL,
                     f'min ego speed {self.m["min_v"]:.2f} m/s')
        self.r.setdefault('limit held while the ambulance is within 8 m of our centreline', (PASS, ''))


class F1(Check):
    def step(self, s):
        v = s['ego_v'] or 0
        if v > 1.0:
            self.m['moving'] = True
        if s['mo_state'] == 'PASSING':
            self.m['max_pass_v'] = max(v, self.m.get('max_pass_v', 0))
        if finite(s['clearance']) and s['mo_state'] in ('APPROACH', 'PASSING'):
            self.m['min_cl'] = min(s['clearance'], self.m.get('min_cl', 99))
        if self.m.get('moving') and v < 0.1 and s['mo_state'] in ('APPROACH', 'PASSING', 'RESUME') \
                and s['opmode'] == 'AUTONOMOUS':
            self.set('ego does not stop', FAIL, f'standstill in {s["mo_state"]}')
        if 'RESUME' in self.seen_mo and s['mo_state'] == 'IDLE':
            self.m.setdefault('idle_after', self.clock())
            if finite(s['lateral']) and abs(s['lateral']) < 0.01:
                self.m['reset'] = True

    def final(self):
        pv = self.m.get('max_pass_v')
        self.set('pass speed at most 2.5 m/s', FAIL if pv is None else PASS if pv <= 2.5 else FAIL,
                 'no PASSING' if pv is None else f'max {pv:.2f} m/s')
        cl = self.m.get('min_cl')
        self.set('clearance at least 1.0 m', MANUAL if cl is None else PASS if cl >= 1.0 else FAIL,
                 'not in status' if cl is None else f'min {cl:.2f} m')
        self.r.setdefault('ego does not stop', (PASS, ''))
        self.set('RESUME, then offset reset to 0', PASS if self.m.get('reset') else FAIL,
                 '' if self.m.get('reset') else f'Move Over seq {self.seen_mo}')


class F2(Check):
    manual = ('stop at least 15 m behind the vehicle (gap below)',)

    def step(self, s):
        if s['mo_state'] == 'PASSING' and 'release_ok' not in self.events:
            self.set('no pass without the operator release', FAIL, 'PASSING before the release')
        if s['mo_state'] == 'HOLD_CLEARANCE' and (s['ego_v'] or 0) < 0.05:
            g = (s['mo'].get('scene') or {}).get('gap_m')
            if finite(g):
                self.m['hold_gap'] = g
        if 'release_refused' in self.events:
            self.set('release accepted', FAIL, 'release refused')

    def final(self):
        self.r.setdefault('no pass without the operator release', (PASS, ''))
        if 'release_ok' in self.events:
            self.r.setdefault('release accepted', (PASS, ''))
        else:
            self.r.setdefault('release accepted', (FAIL, 'no release'))
        self.set('RESUME after the release', PASS if 'RESUME' in self.seen_mo else FAIL)
        if 'hold_gap' in self.m:
            self.r['stop at least 15 m behind the vehicle (gap below)'] = (
                MANUAL, f'Move Over scene gap at hold {self.m["hold_gap"]:.1f} m')


class G(Check):
    def step(self, s):
        k = self.since('kill')
        if s['mrm'] not in (None, 'NORMAL'):
            self.set('no MRM', FAIL, s['mrm'])
        if k is None:
            if s['state'] == 'STOPPING':
                self.set('kill happened during approaching', FAIL, 'STOPPING before the kill')
            return
        self.set('kill happened during approaching', PASS, f'tau {self.events["kill"].get("tau")}')
        if s['alarm'] and 'alarm' not in self.m:
            self.m['alarm'] = k
            self.set('alarm within 1 s', PASS if k <= 1.0 else FAIL, f'{k:.2f} s')
        if 'alarm' not in self.m and k > 1.0:
            self.set('alarm within 1 s', FAIL, 'no alarm 1 s after the kill')
        v = s['ego_v'] or 0
        if v < 0.05 and 'stop' not in self.m:
            self.m['stop'] = k
            self.set('ego stops', PASS, f'standstill {k:.1f} s after the kill')
        if 'stop' in self.m and v > 0.3:
            self.set('no automatic release before reset_stop', FAIL, f'ego moved {v:.1f} m/s')
        pid0 = self.events['kill'].get('pid')
        if s['hb_pid'] and pid0 and s['hb_pid'] != pid0 and s['hb_age'] is not None and s['hb_age'] < 0.5 \
                and 'respawn' not in self.m:
            self.m['respawn'] = k
            self.set('respawn not earlier than 12 s', PASS if k >= 12.0 else FAIL, f'new heartbeat {k:.1f} s')
            self.set('watchdog stop adopted', PASS if (s['hb'] or {}).get('watchdog_stop_adopted') else FAIL,
                     f'mode {s["hb_mode"]}')
        if 'respawn' in self.m and OWN_SOURCE in s['stopped_sources'] and \
                WATCHDOG_SOURCE not in s['stopped_sources']:
            self.m['handover'] = True

    def final(self):
        self.r.setdefault('kill happened during approaching', (FAIL, 'no kill'))
        for c in ('alarm within 1 s', 'ego stops', 'respawn not earlier than 12 s', 'watchdog stop adopted'):
            self.r.setdefault(c, (FAIL, 'not observed'))
        self.set('gate stop handed over to the node', PASS if self.m.get('handover') else FAIL)
        self.r.setdefault('no MRM', (PASS, ''))
        self.r.setdefault('no automatic release before reset_stop', (PASS, ''))




class P1(Check):
    def step(self, s):
        if s.get('native_state') in ('PULLING_OVER', 'WAITING_FOR_AMBULANCE'):
            self.set('native pull-over started', PASS, s.get('native_state'))
        if s.get('native_state') == 'WAITING_FOR_AMBULANCE':
            self.set('held on selected shoulder', PASS, str(s.get('shoulder_id')))
        if s.get('native_state') in ('RETURNING', 'ENGAGING', 'COMPLETED'):
            self.set('return lifecycle observed', PASS, s.get('native_state'))
        if (s.get('native_state') == 'COMPLETED' and finite(s.get('actual_lateral'))
                and abs(s['actual_lateral']) < .5 and (s.get('ego_v') or 0) > .5):
            self.set('completed return to original lane', PASS, f"offset {s['actual_lateral']:.2f} m")

    def final(self):
        for c in ('native pull-over started', 'held on selected shoulder', 'return lifecycle observed',
                  'completed return to original lane'):
            self.r.setdefault(c, (FAIL, 'not observed'))


class P2(Check):
    def step(self, s):
        if s.get('native_state') in ('PULLING_OVER', 'RETURNING'):
            self.set('no shoulder maneuver for 15 m/s case', FAIL, s.get('native_state'))
        if s.get('state') == 'STOPPING' and s.get('yield_mode') == 'IN_LANE':
            self.set('in-lane fallback selected', PASS, s.get('mode_reason') or '')

    def final(self):
        self.r.setdefault('in-lane fallback selected', (FAIL, 'no in-lane STOPPING observed'))
        self.r.setdefault('no shoulder maneuver for 15 m/s case', (PASS, ''))


class P3(Check):
    def step(self, s):
        if s.get('native_state') == 'WAITING_FOR_AMBULANCE':
            self.set('on shoulder before source cancellation', PASS, str(s.get('shoulder_id')))
        if self.since('srm_cancel') is not None and s.get('native_state') == 'WAITING_FOR_AMBULANCE':
            self.set('SRM-timeout held on shoulder', PASS, '')
            if (s.get('status') or {}).get('srm_hold', {}).get('active'):
                self.set('SRM-timeout policy active', PASS, (s.get('status') or {}).get('srm_hold', {}).get('case', ''))
        if s.get('native_state') in ('RETURNING', 'ENGAGING', 'COMPLETED'):
            self.set('return after timeout grant', PASS, s.get('native_state'))

    def final(self):
        for c in ('on shoulder before source cancellation', 'SRM-timeout held on shoulder',
                  'SRM-timeout policy active', 'return after timeout grant'):
            self.r.setdefault(c, (FAIL, 'not observed'))


class P4(Check):
    def step(self, s):
        k = self.since('kill')
        if k is None:
            if s.get('hb_mode') == 'pulling_over' and s.get('native_state') == 'PULLING_OVER':
                self.set('kill target pulling_over observed', PENDING, '')
            return
        self.set('kill target pulling_over observed', PASS, '')
        if s.get('alarm') and 'watchdog operator alarm' not in self.r:
            self.set('watchdog operator alarm', PASS if k <= 1. else FAIL,
                     f"{k:.2f} s: " + ((s.get('sup') or {}).get('message') or ''))
        if s.get('mrm') not in (None, 'NORMAL'):
            self.set('no MRM', FAIL, s.get('mrm'))
        if finite(s.get('ego_v')) and abs(s['ego_v']) < .05:
            self.m['stopped'] = True
            self.set('ego stopped and held', PASS, '')
        elif self.m.get('stopped') and finite(s.get('ego_v')) and abs(s['ego_v']) > .3:
            self.set('ego stopped and held', FAIL, f"moved {s['ego_v']:.2f} m/s after stopping")
        if WATCHDOG_SOURCE in s.get('stopped_sources', []):
            self.set('watchdog stop latched', PASS, '')
        if s.get('native_state') in ('RETURNING', 'ENGAGING'):
            self.set('no automatic return', FAIL, s.get('native_state'))
        elif s.get('hb_mode') in ('pulling_over', 'on_shoulder', 'returning') or WATCHDOG_SOURCE in s.get('stopped_sources', []):
            self.set('no automatic return', PASS, s.get('hb_mode') or 'watchdog stop')

    def final(self):
        self.r.setdefault('no MRM', (PASS, ''))
        for c in ('kill target pulling_over observed', 'watchdog operator alarm',
                  'watchdog stop latched', 'no automatic return', 'ego stopped and held'):
            self.r.setdefault(c, (FAIL, 'not observed'))


CHECKS = {'p1': P1, 'p2': P2, 'p3': P3, 'p4': P4, 'a': A, 'b': B, 'c': C_, 'd1': Oncoming, 'd2': WrongWay, 'e': E, 'f1': F1, 'f2': F2, 'g': G}
