"""SIM ONLY. Scenario automation, operator actions and shutdown for MANUAL_RUN.md.

Every action is refused unless the safety lock holds (re-checked right before each
command), except starting the sim / yield node / generator, Stop, Shutdown and the leftover
kill. All commands come verbatim from commands.py. Shell access goes through ``Shell`` and
the ROS state through ``monitor`` (snapshot(), current_lock()), so the logic is unit-testable
with fakes."""
import collections
import os
import re
import signal
import subprocess
import threading
import time

from . import checks as K
from . import commands as C
from .monitor import finite

RUN_DIR = os.path.expanduser('~/.cache/ev_test_panel')
RUN_ALL = ('a', 'b', 'c', 'd1', 'd2', 'e', 'f1', 'f2', 'g', 'p1', 'p2', 'p3', 'p4')
TERMINALS = {'t1': ('T1 sim', C.T1), 't2': ('T2 yield + supervisor', C.T2), 't3': ('T3 generator', C.T3)}
NOT_SIM = re.compile(r'emergency_yield|yield_supervisor|fake_srm_action')   # leftovers without the sim


class Stopped(Exception):
    pass


class LockError(RuntimeError):
    pass


class Proc:
    def __init__(self, popen):
        self.p = popen
        self.pid = popen.pid

    def poll(self):
        return self.p.poll()

    def interrupt(self):
        if self.p.poll() is None:
            try:
                os.killpg(self.p.pid, signal.SIGINT)
            except ProcessLookupError:
                pass


class Shell:
    """Real shell: bash -c with the inherited (sourced) environment, own session per command."""

    def run(self, cmd, timeout):
        p = subprocess.Popen(['bash', '-c', cmd], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                             start_new_session=True)
        try:
            out, _ = p.communicate(timeout=timeout)
        except subprocess.TimeoutExpired:
            os.killpg(p.pid, signal.SIGINT)
            out, _ = p.communicate()
            out += '\n[timeout]'
        return p.returncode, out

    def spawn(self, cmd, on_line):
        p = subprocess.Popen(['bash', '-c', cmd], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                             start_new_session=True)

        def reader():
            for ln in p.stdout:
                on_line(ln.rstrip())
            p.wait()
            on_line(f'exited rc={p.returncode}')
        threading.Thread(target=reader, daemon=True).start()
        return Proc(p)

    def terminal(self, title, script):
        subprocess.Popen(['gnome-terminal', '--title', title, '--', 'bash', '-c', script],
                         stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

    @staticmethod
    def pidfile(key):
        return os.path.join(RUN_DIR, key + '.pgid')

    def term_pgid(self, key):
        try:
            with open(self.pidfile(key)) as f:
                pg = int(f.read().strip())
            os.killpg(pg, 0)
            return pg
        except (OSError, ValueError):
            return None

    @staticmethod
    def session_pids(sid, children_only=True):
        out = subprocess.run(['ps', '-eo', 'pid=,sid='], capture_output=True, text=True).stdout
        return [int(p) for p, s in (ln.split() for ln in out.splitlines())
                if int(s) == sid and not (children_only and int(p) == sid)]

    def signal_group(self, pg, sig):
        try:
            os.killpg(pg, sig)
        except ProcessLookupError:
            pass

    def kill(self, pid, sig=signal.SIGKILL):
        try:
            os.kill(pid, sig)
            return True
        except ProcessLookupError:
            return False

    def remove_pidfile(self, key):
        try:
            os.remove(self.pidfile(key))
        except OSError:
            pass

    @staticmethod
    def ancestors():
        pids, pid = set(), os.getpid()
        while pid > 1:
            pids.add(pid)
            try:
                with open(f'/proc/{pid}/stat') as f:
                    pid = int(f.read().rsplit(')', 1)[1].split()[1])
            except (OSError, ValueError, IndexError):
                break
        return pids


class Runner:
    def __init__(self, monitor, shell=None, log_path=None, clock=time.monotonic, sleep=time.sleep):
        self.monitor = monitor
        self.shell = shell or Shell()
        self.clock, self.sleep = clock, sleep
        self.busy = None
        self.step = ''
        self.scenario = None          # key of the running / last scenario
        self.check = None
        self.results = {}             # key -> verdict text
        self.details = {}             # key -> check lines
        self.run_all = None           # dict(index, keys) while Run all is active
        self.leftovers = []
        self.stop_evt = threading.Event()
        self.procs = {}
        self.log_lines = collections.deque(maxlen=400)
        self.seq = 0
        self.log_path = log_path
        self.lock = threading.Lock()
        os.makedirs(RUN_DIR, exist_ok=True)

    # ------------------------------------------------------------- logging, commands
    def log(self, text):
        line = time.strftime('%H:%M:%S ') + text
        with self.lock:
            self.seq += 1
            self.log_lines.append((self.seq, line))
        if self.log_path:
            with open(self.log_path, 'a') as f:
                f.write(line + '\n')

    def guard(self):
        ok, why = self.monitor.current_lock()
        if not ok:
            raise LockError('SAFETY LOCK: ' + why)

    def run(self, cmd, timeout=60, guard=True, show=None):
        if guard:
            self.guard()
        self.log('$ ' + cmd)
        rc, out = self.shell.run(cmd, timeout)
        lines = [ln for ln in (out or '').strip().splitlines() if ln.strip()]
        shown = [ln for ln in lines if show is None or re.search(show, ln)]
        self.log(f'  -> rc={rc} ' + (' | '.join(shown[-4:]) if shown else '(no output)'))
        return rc, out or ''

    def call_ok(self, cmd, guard=True):
        rc, out = self.run(cmd, guard=guard, show=r'success|Error|error|timeout|waiting')
        ok = 'success=True' in out
        self.log(f'  {"OK" if ok else "FAILED"}: {cmd.split()[3] if cmd.startswith("ros2 service") else cmd[:40]}')
        return ok

    def spawn(self, name, cmd):
        self.guard()
        self.log(f'$ [{name}] ' + cmd)

        def on_line(ln):
            if ln and re.search(r'Goal|status|success|message|passed|min_abs|elapsed|RESUME|travelled|rror|exited',
                                ln) and not re.match(r'\s*(passed|ambulance|ego|gap|distance)', ln):
                self.log(f'  [{name}] {ln.strip()}')
        p = self.shell.spawn(cmd, on_line)
        self.procs[name] = p
        return p

    def interrupt(self, name):
        p = self.procs.get(name)
        if p and p.poll() is None:
            self.log(f'Ctrl-C [{name}]')
            p.interrupt()

    # ------------------------------------------------------------- request entry points
    def request(self, name, scenario_ok=False):
        """Start action ``name`` in a thread: (accepted, message)."""
        fn = getattr(self, 'do_' + name, None)
        if fn is None:
            return False, f'unknown action {name}'
        if self.busy and not (scenario_ok and self.busy.startswith('scenario')):
            return False, f'busy with {self.busy}'
        if name not in ('start_sim', 'start_yield', 'start_generator', 'shutdown', 'shutdown_all',
                         'kill_leftovers'):
            ok, why = self.monitor.current_lock()
            if not ok:
                self.log(f'{name} REFUSED: SAFETY LOCK: {why}')
                return False, 'SAFETY LOCK: ' + why
        owner = not self.busy
        if owner:
            self.busy = name

        def body():
            try:
                fn()
            except Exception as exc:     # every failure goes to the log
                self.log(f'{name} FAILED: {exc}')
            finally:
                if owner and self.busy == name:
                    self.busy = None
        threading.Thread(target=body, daemon=True).start()
        return True, f'{name} started'

    def request_scenario(self, key):
        if key not in C.SCENARIOS:
            return False, f'unknown scenario {key}'
        if self.busy:
            return False, f'busy with {self.busy}'
        ok, why = self.monitor.current_lock()
        if not ok:
            self.log(f'scenario {key} REFUSED: SAFETY LOCK: {why}')
            return False, 'SAFETY LOCK: ' + why
        self.busy = 'scenario ' + key
        self.stop_evt.clear()

        def body():
            try:
                self.scenario_run(key)
            finally:
                if self.busy == 'scenario ' + key:
                    self.busy = None
        threading.Thread(target=body, daemon=True).start()
        return True, f'scenario {key} started'

    def request_run_all(self):
        if self.busy:
            return False, f'busy with {self.busy}'
        ok, why = self.monitor.current_lock()
        if not ok:
            return False, 'SAFETY LOCK: ' + why
        self.busy = 'run_all'
        self.stop_evt.clear()

        def body():
            try:
                self.run_all_body()
            except Exception as exc:
                self.log(f'RUN ALL FAILED: {exc}')
            finally:
                self.run_all = None
                if self.busy in ('run_all',) or (self.busy or '').startswith('scenario'):
                    self.busy = None
        threading.Thread(target=body, daemon=True).start()
        return True, 'run all started'

    def request_stop(self):
        self.stop_evt.set()
        for n in ('goal', 'confirm', 'waitdist'):
            self.interrupt(n)
        return True, 'stop requested'

    def request_shutdown(self, include_sim):
        """Stop whatever runs, then shut down (always accepted unless a shutdown runs)."""
        if self.busy == 'shutdown':
            return False, 'shutdown already running'
        self.request_stop()

        def body():
            end = self.clock() + 20
            while self.busy and self.clock() < end:
                self.sleep(0.2)
            self.busy = 'shutdown'
            try:
                self._shutdown(include_sim)
            except Exception as exc:
                self.log(f'SHUTDOWN error: {exc}')
            finally:
                self.busy = None
        threading.Thread(target=body, daemon=True).start()
        return True, 'shutdown started'

    # ------------------------------------------------------------- setup terminals
    def _start_terminal(self, key):
        s = self.monitor.snapshot()
        g = s['graph']
        domain = getattr(self.monitor, 'domain', '0')
        if domain != '0':
            raise RuntimeError(f'REFUSED: ROS_DOMAIN_ID is {domain!r}, the sim uses 0')
        if g.get('vehicle'):
            raise RuntimeError('REFUSED: vehicle nodes present: ' + ', '.join(g['vehicle']))
        if key == 't1' and (g.get('sim') or g.get('autoware')):
            raise RuntimeError('REFUSED: an Autoware stack is already running on this ROS domain')
        if key in ('t2', 't3') and not g.get('sim'):
            raise RuntimeError('REFUSED: start the planning simulator first')
        if key == 't2' and g.get('yield_pid'):
            raise RuntimeError(f'REFUSED: a yield node is already running (pid {g["yield_pid"]})')
        if key == 't3' and g.get('generator'):
            raise RuntimeError('REFUSED: the generator is already running')
        if self.shell.term_pgid(key):
            raise RuntimeError(f'REFUSED: {key.upper()} already started')
        title, cmd = TERMINALS[key]
        lines = list(C.SOURCE_LINES)
        if key == 't1' and getattr(self, 'adapi_overlay', False):
            lines.insert(2, C.ADAPI_OVERLAY)
        script = ('trap true INT; echo $$ > ' + self.shell.pidfile(key) + '; ' + '; '.join(lines) +
                  f'; echo "$ {cmd}"; {cmd}; echo; echo "[{key.upper()} exited]"; read -r -p "Enter closes" _')
        self.log(f'{key.upper()}: gnome-terminal: {cmd}')
        self.shell.terminal(title, script)

    def do_start_sim(self):
        self._start_terminal('t1')

    def do_start_yield(self):
        self._start_terminal('t2')

    def do_start_generator(self):
        self._start_terminal('t3')

    # ------------------------------------------------------------- prep
    def do_reset(self):
        snapshot = self.monitor.snapshot()
        status = snapshot.get('status') or {}
        if (snapshot.get('sup') or {}).get('pullover_interrupted') or (status.get('yield_mode') or {}).get('operator_hold'):
            raise RuntimeError('interrupted pull-over: keep stopped; manual route recovery required (MANUAL_RUN p4)')
        self.log('RESET: change_to_stop, zero simulator side shift, initialize, sleep 3, clear_route, set_route_points')
        stopped = self.call_ok(C.STOP)
        if not stopped:
            raise RuntimeError('change_to_stop failed')
        rc, _ = self.run(C.RESET_LATERAL, timeout=10)
        if rc:
            raise RuntimeError('simulator lateral reset failed')
        ok = [stopped, self.call_ok(C.INIT)]
        self.sleep(3)
        ok += [self.call_ok(C.CLEAR), self.call_ok(C.ROUTE)]
        self.log('RESET ' + ('OK' if all(ok) else f'FAILED (per call: {ok})'))
        if not all(ok):
            raise RuntimeError('reset failed')

    def do_engage(self):
        end = self.clock() + 30
        while not self.monitor.snapshot()['auto_ok'] and self.clock() < end:
            self.sleep(0.5)
        for _ in range(4):
            if self.call_ok(C.ENGAGE):
                return
            self.sleep(3)
        raise RuntimeError('engage failed')

    # ------------------------------------------------------------- operator
    def do_confirm_resume(self):
        ok = self.call_ok(C.CONFIRM)
        if ok and self.check:
            self.check.event('confirm_ok')

    def do_release_yield(self):
        ok = self.call_ok(C.RELEASE)
        if self.check:
            self.check.event('release_ok' if ok else 'release_refused')

    def do_operator_release(self):
        if self.monitor.snapshot()['mo_state'] != 'HOLD_CLEARANCE':
            raise RuntimeError('operator release only while Move Over is HOLD_CLEARANCE')
        self.do_release_yield()

    def do_watchdog_recovery(self):
        """MANUAL_RUN 5.2. The caller confirmed "Scene clear?"."""
        sup = self.monitor.snapshot().get('sup') or {}
        if sup.get('pullover_interrupted') or sup.get('last_mode') in ('pulling_over', 'on_shoulder', 'returning'):
            raise RuntimeError('pull-over watchdog recovery is manual: restore the original route at standstill; see MANUAL_RUN p4')
        self.log('RECOVERY 5.2 (operator confirmed: scene clear)')
        if not self.call_ok(C.STOP):
            raise RuntimeError('change_to_stop failed')
        rc, out = self.run(C.RESET_STOP, timeout=60, show=r'success|inhibited|sources|rror')
        if '"success": true' not in out:
            raise RuntimeError('reset_stop did not report success')
        pid0 = self.monitor.snapshot()['hb_pid']
        self.run(C.RESTART_NODE, timeout=5)
        self.log(f'waiting for a heartbeat with a new pid (old {pid0}) and a mode other than inhibited')
        end = self.clock() + 60
        while True:
            s = self.monitor.snapshot()
            if s['hb_pid'] and s['hb_pid'] != pid0 and s['hb_age'] is not None and s['hb_age'] < 0.5 \
                    and s['hb_mode'] != 'inhibited':
                break
            if self.clock() > end:
                raise RuntimeError('no heartbeat from a restarted node within 60 s')
            self.sleep(0.5)
        self.sleep(1.5)
        s = self.monitor.snapshot()
        mv = s['maxv'] or {}
        self.log(f'  heartbeat pid {s["hb_pid"]} mode {s["hb_mode"]}; max_velocity {mv.get("v")} '
                 f'from {mv.get("sender")}')
        if mv.get('v') == 0 and 'emergency' in str(mv.get('sender')):
            raise RuntimeError('max_velocity still 0 from the yield node: not re-engaging')
        self.do_engage()
        self.log('RECOVERY done')

    # ------------------------------------------------------------- scenarios
    def _set_step(self, text):
        self.step = text
        self.log(f'  step: {text}')

    def _check_stop(self):
        if self.stop_evt.is_set():
            raise Stopped()

    def scenario_run(self, key, auto_release=False):
        """One scenario, synchronously. Returns the verdict text."""
        label, _, dist, goal, confirm, kill = C.SCENARIOS[key]
        chk = self.check = K.CHECKS[key](key, clock=self.clock)
        self.scenario = key
        self.results[key] = 'running'
        self.log(f'===== SCENARIO {label} =====')
        try:
            self._set_step('reset')
            self.do_reset()
            speed_cmd = {'p1': C.EGO_SPEED_SET_5, 'p2': C.EGO_SPEED_SET_11,
                         'p3': C.EGO_SPEED_SET_5, 'p4': C.EGO_SPEED_SET_5}.get(key)
            if speed_cmd:
                self._set_step('set sim ego speed cap')
                self.run(speed_cmd, timeout=10)
            self._check_stop()
            self._set_step('engage')
            self.do_engage()
            self._check_stop()
            if dist:
                self._set_step(f'waitdist {dist} m')
                p = self.spawn('waitdist', C.waitdist(dist))
                while p.poll() is None:
                    if self.stop_evt.is_set():
                        self.interrupt('waitdist')
                        raise Stopped()
                    self.sleep(0.2)
            self._set_step('send_goal' + (' + confirm loop' if confirm else ''))
            gp = self.spawn('goal', goal)
            cp = self.spawn('confirm', C.CONFIRM_LOOP) if confirm else None
            settle_end = None
            hold_since = None
            while True:
                s = self.monitor.snapshot()
                # After the deliberate kill, keep observing the watchdog through
                # the expected loss of yield status/PID. This grants no command
                # authority: every later command still calls guard(). Loss of
                # the simulator or appearance of a vehicle still stops the run.
                expected_loss = (key in ('g', 'p4') and 'kill' in chk.events
                    and getattr(self.monitor, 'domain', '0') == '0'
                    and s['graph'].get('sim') and not s['graph'].get('vehicle'))
                if not s['lock'][0] and not expected_loss:
                    self.log('SAFETY LOCK during the scenario: ' + s['lock'][1] + ' -> stopping the goal')
                    self.stop_evt.set()
                # Register the confirm edge before sampling the same heartbeat;
                # the yield can transition through RESUMING between two 10 Hz
                # monitor samples after the Trigger response succeeds.
                if cp is not None and cp.poll() == 0 and 'confirm_ok' not in chk.events:
                    s = self.monitor.snapshot()
                    chk.event('confirm_ok', state=s['state'])
                chk.sample(s)
                kill_ready = (s['hb_mode'] == 'pulling_over' and s['native_state'] == 'PULLING_OVER') if key == 'p4' else (
                    s['hb_mode'] == 'approaching' and finite(s['tau']) and s['tau'] <= 21.0)
                if kill and 'kill' not in chk.events and kill_ready:
                    chk.event('kill', pid=s['hb_pid'], tau=s['tau'], mode=s['hb_mode'], native_state=s['native_state'])
                    self._set_step('kill -9 during ' + ('PULLING_OVER' if key == 'p4' else f'approaching, tau {s["tau"]:.1f} s'))
                    self.run(C.KILL9, timeout=5)
                if auto_release and s['mo_state'] == 'HOLD_CLEARANCE' and 'release_ok' not in chk.events:
                    if (s['ego_v'] or 0) < 0.05:
                        hold_since = hold_since or self.clock()
                        if self.clock() - hold_since >= 8.0:
                            self._set_step('Run all: operator release after 8 s standstill in HOLD_CLEARANCE')
                            self.do_release_yield()
                    else:
                        hold_since = None
                if key == 'p3' and 'srm_cancel' not in chk.events and s.get('native_state') == 'WAITING_FOR_AMBULANCE':
                    rc, out = self.run(C.CANCEL_GOAL, timeout=10)
                    if rc or 'return_code=0' not in out:
                        raise RuntimeError('p3 source cancellation was not accepted')
                    chk.event('srm_cancel')
                    self.log('p3: SRM-only action canceled while held on the shoulder; waiting for timeout policy')
                if gp.poll() is not None and 'goal_end' not in chk.events:
                    chk.event('goal_end')
                    self._set_step('goal ended: settling')
                    settle_end = self.clock() + (90 if key == 'p3' else 30 if key in ('g', 'p4') else 60 if key == 'p1' else 25)
                if self.stop_evt.is_set():
                    raise Stopped()
                if settle_end:
                    settled = (s['state'] in ('IDLE', None) and s['mo_state'] in ('IDLE', None)
                               and s['limit'] is None and key != 'g')
                    if settled:
                        chk.m.setdefault('settled', self.clock())
                    else:
                        chk.m.pop('settled', None)
                    if (settled and self.clock() - chk.m['settled'] > 4) or self.clock() > settle_end:
                        break
                self.sleep(0.1)
            self.interrupt('confirm')
            chk.finish()
            verdict = chk.verdict()
            self.log(f'SCENARIO {label}: {verdict}')
            for ln in chk.lines():
                self.log('  ' + ln)
            if key == 'g':
                self.log('g: the node holds the stop; recover with "Watchdog recovery (5.2)"')
            self._set_step('done')
        except Stopped:
            verdict = 'STOPPED'
            self.log(f'SCENARIO {label} STOPPED by the operator (no verdict)')
            self._set_step('stopped')
        except Exception as exc:
            verdict = 'ABORTED'
            self.log(f'SCENARIO {label} ABORTED: {exc}')
            self._set_step(f'aborted: {exc}')
        finally:
            for n in ('waitdist', 'goal', 'confirm'):
                self.interrupt(n)
            if key in ('p1', 'p2', 'p3', 'p4'):
                # Clear only the sim velocity cap this scenario set, even on failure.
                self.run(C.EGO_SPEED_CLEAR, timeout=10, guard=False)
        self.results[key] = verdict
        self.details[key] = chk.lines()
        return verdict

    def run_all_body(self):
        self.run_all = dict(index=0, keys=list(RUN_ALL))
        self.log('===== RUN ALL: ' + ', '.join(RUN_ALL) + ' =====')
        for i, key in enumerate(RUN_ALL):
            self.run_all['index'] = i
            if self.stop_evt.is_set():
                break
            self.busy = 'scenario ' + key
            verdict = self.scenario_run(key, auto_release=(key == 'f2'))
            self.busy = 'run_all'
            if verdict == 'STOPPED':
                break
            if key == 'g':
                self.log('Run all: watchdog recovery after g (the scenario has ended)')
                try:
                    self.do_watchdog_recovery()
                except Exception as exc:
                    self.log(f'Run all: recovery FAILED: {exc}')
        self.log('RUN ALL summary: ' + ', '.join(f'{k}={self.results.get(k, "-")}' for k in RUN_ALL))

    # ------------------------------------------------------------- shutdown
    def _stop_terminal(self, key, wait_s):
        pg = self.shell.term_pgid(key)
        if pg is None:
            self.log(f'{key.upper()}: not started by the backend (or gone); stop it yourself if it runs')
            return
        self.log(f'{key.upper()}: Ctrl-C (SIGINT to process group {pg})')
        self.shell.signal_group(pg, signal.SIGINT)
        end = self.clock() + wait_s
        while self.clock() < end and self.shell.session_pids(pg):
            self.sleep(0.5)
        for sig in (signal.SIGTERM, signal.SIGKILL):
            pids = self.shell.session_pids(pg)
            if pids:
                self.log(f'{key.upper()}: still running, {sig.name} to {pids}')
                for pid in pids:
                    self.shell.kill(pid, sig)
                self.sleep(5)
        self.shell.signal_group(pg, signal.SIGHUP)     # closes the window (bash waits at "Enter closes")
        self.shell.remove_pidfile(key)

    def find_leftovers(self, include_sim):
        rc, out = self.run(C.LEFTOVERS, guard=False)
        mine = self.shell.ancestors()
        left = []
        for ln in out.splitlines():
            if not ln.strip():
                continue
            pid = int(ln.split()[0])
            # MANUAL_RUN's grep also matches this backend and the panel ([f]ake_srm is in their paths)
            if pid in mine or 'ev_test' in ln:
                continue
            if not include_sim and not NOT_SIM.search(ln):
                continue
            left.append(ln.strip())
        return left

    def _shutdown(self, include_sim):
        self.request_stop()
        self.sleep(1)
        self.log('===== SHUTDOWN ' + ('ALL (section 6)' if include_sim else '(everything except the sim)') + ' =====')
        s = self.monitor.snapshot()
        last_state = s['state']
        if s['graph'].get('sim'):
            self.call_ok(C.STOP, guard=False)
        self._stop_terminal('t2', 20)
        if last_state not in (None, 'IDLE') and s['graph'].get('sim'):
            self.log(f'last yield state {last_state}: reset_stop')
            self.run(C.RESET_STOP, timeout=60, guard=False, show=r'success|inhibited|sources|rror')
        self._stop_terminal('t3', 15)
        if include_sim:
            self._stop_terminal('t1', 60)
            self.run(C.DAEMON_STOP, guard=False)
        self.leftovers = self.find_leftovers(include_sim)
        if self.leftovers:
            self.log('LEFTOVERS (not killed; use Kill leftovers):\n  ' + '\n  '.join(self.leftovers))
        else:
            self.log('leftover check: none')
        if include_sim:
            self.run(C.BACK_TO_BRANCH, guard=False)
        self.log('SHUTDOWN done')

    def do_shutdown(self):
        self._shutdown(False)

    def do_shutdown_all(self):
        self._shutdown(True)

    def do_kill_leftovers(self):
        include_sim = not self.monitor.snapshot()['graph'].get('sim')
        current = set(self.find_leftovers(include_sim))
        for ln in self.leftovers:
            if ln in current:
                pid = int(ln.split()[0])
                if self.shell.kill(pid):
                    self.log(f'  killed {pid}')
        self.leftovers = self.find_leftovers(include_sim)

    # ------------------------------------------------------------- status
    def status(self):
        chk = self.check
        with self.lock:
            log = list(self.log_lines)[-60:]
            seq = self.seq
        return dict(
            busy=self.busy, step=self.step, scenario=self.scenario,
            scenario_label=C.SCENARIOS[self.scenario][0] if self.scenario else None,
            verdict=(self.results.get(self.scenario) if self.scenario else None),
            check_lines=chk.lines() if chk else [], results=dict(self.results),
            run_all=dict(self.run_all) if self.run_all else None, leftovers=list(self.leftovers),
            log=[ln for _, ln in log], log_seq=seq)
