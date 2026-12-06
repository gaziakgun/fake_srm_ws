#!/usr/bin/env python3
"""SIM ONLY test panel for /home/gazi/ev_classifier_work/MANUAL_RUN.md (ev-classifier-freeze-2).

Buttons run exactly the MANUAL_RUN.md commands (commands.py). Every action except starting
the sim / yield node / generator and stopping things is refused unless the planning
simulator is running AND the yield node runs the sim profile (ros_monitor.Monitor._lock).
The panel itself only subscribes; it publishes nothing.

Start: /home/gazi/ev_classifier_work/panel/run_panel.sh
Test hook: --script start,a,f1,shutdown [--shots DIR] clicks those buttons in order, then exits."""
import argparse
import faulthandler
import os
import re
import signal
import subprocess
import sys
import threading
import time

from PyQt5 import QtCore, QtGui, QtWidgets

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
import checks as K                      # noqa: E402
import commands as C                    # noqa: E402
from ros_monitor import Monitor, OWN_SOURCE, WATCHDOG_SOURCE, finite   # noqa: E402

RUN_DIR = os.path.expanduser('~/.cache/ev_test_panel')
GREY, GREEN, YELLOW, RED = '#9e9e9e', '#2e7d32', '#f9a825', '#c62828'
MPH = 2.23694


def fmt(v, n=1, unit=''):
    return '–' if not finite(v) else f'{v:.{n}f}{unit}'


class Light(QtWidgets.QLabel):
    def __init__(self, size=14):
        super().__init__()
        self.size = size
        self.setFixedSize(size, size)
        self.color(GREY)

    def color(self, c):
        self.setStyleSheet(f'background:{c}; border-radius:{self.size // 2}px; border:1px solid #555;')


class Plot(QtWidgets.QWidget):
    """60 s rolling plot: ego speed, ambulance gap, tau (one strip each, own scale)."""
    SERIES = (('ego speed m/s', 1, '#1565c0'), ('ambulance gap m', 2, '#6a1b9a'), ('tau s', 3, '#ef6c00'))

    def __init__(self, monitor):
        super().__init__()
        self.monitor = monitor
        self.setMinimumHeight(170)

    def paintEvent(self, _):
        p = QtGui.QPainter(self)
        p.setRenderHint(QtGui.QPainter.Antialiasing)
        w, h = self.width(), self.height()
        p.fillRect(0, 0, w, h, QtGui.QColor('#fafafa'))
        now = time.monotonic()
        hist = [x for x in list(self.monitor.history) if now - x[0] <= 60]
        strip = h / len(self.SERIES)
        left = 48
        for i, (name, idx, col) in enumerate(self.SERIES):
            y0 = i * strip
            vals = [(t, x[idx]) for x in hist for t in [x[0]] if finite(x[idx])]
            p.setPen(QtGui.QColor('#ddd'))
            p.drawLine(left, int(y0 + strip - 1), w, int(y0 + strip - 1))
            p.setPen(QtGui.QColor(col))
            p.drawText(left + 4, int(y0 + 12), name)
            if not vals:
                continue
            lo, hi = min(v for _, v in vals), max(v for _, v in vals)
            if idx == 1:
                lo, hi = 0.0, max(hi, 12.0)
            if hi - lo < 1e-6:
                lo, hi = lo - 1, hi + 1
            p.setPen(QtGui.QColor('#555'))
            p.drawText(2, int(y0 + 12), f'{hi:.0f}')
            p.drawText(2, int(y0 + strip - 3), f'{lo:.0f}')
            if lo < 0 < hi:
                yz = y0 + strip - 4 - (0 - lo) / (hi - lo) * (strip - 16)
                p.setPen(QtGui.QPen(QtGui.QColor('#bbb'), 1, QtCore.Qt.DashLine))
                p.drawLine(left, int(yz), w, int(yz))
            pen = QtGui.QPen(QtGui.QColor(col), 2)
            p.setPen(pen)
            pts = [QtCore.QPointF(left + (w - left) * (1 - (now - t) / 60.0),
                                  y0 + strip - 4 - (v - lo) / (hi - lo) * (strip - 16)) for t, v in vals]
            for a, b in zip(pts, pts[1:]):
                p.drawLine(a, b)
        p.end()


class Bridge(QtCore.QObject):
    log = QtCore.pyqtSignal(str)
    ask = QtCore.pyqtSignal(str, object)     # question, threading.Event-holder dict


class Panel(QtWidgets.QMainWindow):
    def __init__(self, args):
        super().__init__()
        os.makedirs(RUN_DIR, exist_ok=True)
        self.args = args
        self.monitor = Monitor()
        self.bridge = Bridge()
        self.bridge.log.connect(self._append_log)
        self.bridge.ask.connect(self._ask_dialog)
        self.procs = {}                 # name -> Popen (local, own session)
        self.busy = None                # name of the running action (None = idle)
        self.scenario = None            # dict(key, check, stop Event, goal Popen)
        self.check = None
        self.stop_evt = threading.Event()
        self.last_yield_state = None
        self.setWindowTitle('EV classifier test panel  —  SIM ONLY')
        self._build()
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self.refresh)
        self.timer.start(200)
        missing = C.check_against_doc()
        self.log('panel started; commands verified against MANUAL_RUN.md' if not missing else
                 'WARNING: commands not found verbatim in MANUAL_RUN.md:\n  ' + '\n  '.join(missing))
        rev = subprocess.run(['git', '-C', C.YIELD_REPO, 'describe', '--tags', '--always'],
                             capture_output=True, text=True).stdout.strip()
        self.log(f'yield repo at {rev} (MANUAL_RUN expects ev-classifier-freeze-2 / 780f28f)')
        if args.script:
            threading.Thread(target=self._script, daemon=True).start()

    # ======================= layout =======================
    def _build(self):
        central = QtWidgets.QWidget()
        root = QtWidgets.QVBoxLayout(central)
        banner = QtWidgets.QLabel('SIM ONLY — planning simulator test panel. Never use on the vehicle.')
        banner.setAlignment(QtCore.Qt.AlignCenter)
        banner.setStyleSheet('background:#b71c1c; color:white; font-size:22px; font-weight:bold; padding:6px;')
        root.addWidget(banner)
        self.lock_label = QtWidgets.QLabel()
        self.lock_label.setStyleSheet('font-size:14px; font-weight:bold; padding:3px;')
        root.addWidget(self.lock_label)

        # ---- indicators ----
        self.ind = {}
        boxes = QtWidgets.QHBoxLayout()
        groups = {
            'Ambulance': ['spawned', 'amb speed', 'gap', 'position'],
            'V2X': ['BSM', 'SRM', 'source', 'rejected', 'latency', 'conflict', 'ambiguity'],
            'Decision': ['class', 'tau', 'yield state', 'Move Over', 'ODD'],
            'Ego': ['ego speed', 'op mode', 'our limit', 'stopped by', 'lateral offset', 'factor'],
            'Safety': ['heartbeat', 'supervisor', 'watchdog stop', 'MRM', 'planner'],
        }
        for title, names in groups.items():
            box = QtWidgets.QGroupBox(title)
            box.setStyleSheet('QGroupBox{font-weight:bold;}')
            grid = QtWidgets.QGridLayout(box)
            for r, n in enumerate(names):
                light, name, val = Light(), QtWidgets.QLabel(n), QtWidgets.QLabel('–')
                val.setWordWrap(True)
                val.setTextInteractionFlags(QtCore.Qt.TextSelectableByMouse)
                if n in ('yield state', 'tau'):
                    val.setStyleSheet('font-size:18px; font-weight:bold;')
                if n == 'class':
                    val.setStyleSheet('font-size:15px; font-weight:bold;')
                grid.addWidget(light, r * 2, 0)
                grid.addWidget(name, r * 2, 1)
                grid.addWidget(val, r * 2, 2)
                if n == 'tau':
                    self.tau_bar = QtWidgets.QProgressBar()
                    self.tau_bar.setRange(0, 100)
                    self.tau_bar.setMaximumHeight(12)
                    self.tau_bar.setTextVisible(False)
                    grid.addWidget(self.tau_bar, r * 2 + 1, 1, 1, 2)
                self.ind[n] = (light, val)
            grid.setColumnStretch(2, 1)
            boxes.addWidget(box, 1)
        root.addLayout(boxes)

        mid = QtWidgets.QHBoxLayout()
        # ---- buttons ----
        bcol = QtWidgets.QVBoxLayout()
        self.btn = {}

        def group(title):
            g = QtWidgets.QGroupBox(title)
            lay = QtWidgets.QVBoxLayout(g)
            lay.setSpacing(3)
            bcol.addWidget(g)
            return lay

        def button(lay, key, text, fn, light=False):
            row = QtWidgets.QHBoxLayout()
            b = QtWidgets.QPushButton(text)
            b.setMinimumHeight(26)
            b.clicked.connect(fn)
            row.addWidget(b, 1)
            if light:
                lt = Light(16)
                row.addWidget(lt)
                self.ind['ready_' + key] = (lt, None)
            lay.addLayout(row)
            self.btn[key] = b
            return b

        lay = group('1. Setup')
        button(lay, 't1', 'Start Sim (T1)', lambda: self.start_terminal('t1'), True)
        self.overlay = QtWidgets.QCheckBox('T1 with the AD API overlay (adapi_v2x_ws)')
        lay.addWidget(self.overlay)
        button(lay, 't2', 'Start Yield + Supervisor (T2)', lambda: self.start_terminal('t2'), True)
        button(lay, 't3', 'Start Generator (T3)', lambda: self.start_terminal('t3'), True)
        lay = group('2. Prep')
        button(lay, 'reset', 'Reset (pose + route)', lambda: self.action('reset', self.do_reset))
        button(lay, 'engage', 'Engage', lambda: self.action('engage', self.do_engage))
        lay = group('3. Scenarios (one at a time)')
        for key, sc in C.SCENARIOS.items():
            b = button(lay, 'sc_' + key, sc[0], lambda _, k=key: self.start_scenario(k))
            b.setStyleSheet('text-align:left; padding-left:6px;')
        button(lay, 'op_release', 'Operator release (f, partly blocking)',
               lambda: self.action('op_release', self.do_release, scenario_ok=True))
        lay = group('4. Operator')
        button(lay, 'confirm', 'Confirm resume', lambda: self.action('confirm', self.do_confirm, scenario_ok=True))
        button(lay, 'release', 'Release yield', lambda: self.action('release', self.do_release, scenario_ok=True))
        button(lay, 'recovery', 'Watchdog recovery (5.2)', self.recovery_clicked)
        lay = group('5. Stop')
        b = button(lay, 'stop', 'Stop scenario (Ctrl-C the goal)', self.stop_scenario)
        b.setStyleSheet('background:#ffcc80; font-weight:bold;')
        b = button(lay, 'shutdown', 'Shutdown all (section 6)', self.shutdown_clicked)
        b.setStyleSheet('background:#ef9a9a; font-weight:bold;')
        bcol.addStretch(1)
        wrap = QtWidgets.QWidget()
        wrap.setLayout(bcol)
        scroll = QtWidgets.QScrollArea()
        scroll.setWidget(wrap)
        scroll.setWidgetResizable(True)
        scroll.setHorizontalScrollBarPolicy(QtCore.Qt.ScrollBarAlwaysOff)
        scroll.setFixedWidth(340)
        mid.addWidget(scroll)

        # ---- scenario info + checks + plot + log ----
        right = QtWidgets.QVBoxLayout()
        self.brief = QtWidgets.QLabel('no status')
        self.brief.setStyleSheet('font-family:monospace; background:#263238; color:#e0f2f1; padding:4px;')
        self.brief.setTextInteractionFlags(QtCore.Qt.TextSelectableByMouse)
        right.addWidget(self.brief)
        split = QtWidgets.QHBoxLayout()
        self.info = QtWidgets.QPlainTextEdit()
        self.info.setReadOnly(True)
        self.info.setPlaceholderText('Pick a scenario: its MANUAL_RUN.md section (expected sequence, fail criteria) '
                                     'shows here.')
        self.result = QtWidgets.QPlainTextEdit()
        self.result.setReadOnly(True)
        self.result.setStyleSheet('font-family:monospace;')
        self.verdict = QtWidgets.QLabel('')
        self.verdict.setStyleSheet('font-size:18px; font-weight:bold;')
        rv = QtWidgets.QVBoxLayout()
        rv.addWidget(self.verdict)
        rv.addWidget(self.result)
        split.addWidget(self.info, 3)
        split.addLayout(rv, 2)
        right.addLayout(split, 3)
        self.plot = Plot(self.monitor)
        right.addWidget(self.plot, 1)
        self.logbox = QtWidgets.QPlainTextEdit()
        self.logbox.setReadOnly(True)
        self.logbox.setMaximumBlockCount(5000)
        self.logbox.setStyleSheet('font-family:monospace; font-size:11px;')
        right.addWidget(self.logbox, 2)
        mid.addLayout(right, 1)
        root.addLayout(mid, 1)
        self.setCentralWidget(central)
        screen = QtWidgets.QApplication.primaryScreen().availableGeometry()
        self.resize(min(1700, screen.width()), min(1050, screen.height()))

    # ======================= logging / commands =======================
    def log(self, text):
        self.bridge.log.emit(time.strftime('%H:%M:%S ') + text)

    def _append_log(self, text):
        self.logbox.appendPlainText(text)
        with open(os.path.join(RUN_DIR, 'panel.log'), 'a') as f:
            f.write(text + '\n')

    def guard(self):
        ok, why = self.monitor.snapshot()['lock']
        if not ok:
            raise RuntimeError('SAFETY LOCK: ' + why)

    def run(self, cmd, timeout=60, guard=True, name=None, show=None):
        """Run one MANUAL_RUN command (bash, inherited sourced env); returns (rc, output)."""
        if guard:
            self.guard()
        self.log('$ ' + cmd)
        p = subprocess.Popen(['bash', '-c', cmd], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                             start_new_session=True)
        if name:
            self.procs[name] = p
        try:
            out, _ = p.communicate(timeout=timeout)
        except subprocess.TimeoutExpired:
            os.killpg(p.pid, signal.SIGINT)
            out, _ = p.communicate()
            out += '\n[timeout]'
        finally:
            if name:
                self.procs.pop(name, None)
        lines = [ln for ln in out.strip().splitlines() if ln.strip()]
        shown = [ln for ln in lines if show is None or re.search(show, ln)]
        self.log(f'  -> rc={p.returncode} ' + (' | '.join(shown[-4:]) if shown else '(no output)'))
        return p.returncode, out

    def call_ok(self, cmd, **kw):
        rc, out = self.run(cmd, show=r'success|response|Error|error|timeout|waiting', **kw)
        ok = 'success=True' in out
        self.log(f'  {"OK" if ok else "FAILED"}: {cmd.split()[3] if cmd.startswith("ros2 service") else cmd[:40]}')
        return ok

    def spawn(self, name, cmd):
        """Background command (send_goal, confirm loop, waitdist); output lines go to the log."""
        self.guard()
        self.log(f'$ [{name}] ' + cmd)
        p = subprocess.Popen(['bash', '-c', cmd], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                             start_new_session=True)
        self.procs[name] = p

        def reader():
            for ln in p.stdout:
                ln = ln.rstrip()
                if ln and re.search(r'Goal|status|success|message|passed|min_abs|elapsed|RESUME|travelled|rror',
                                    ln) and not re.match(r'\s*(passed|ambulance|ego|gap|distance)', ln):
                    self.log(f'  [{name}] {ln.strip()}')
            p.wait()
            self.log(f'  [{name}] exited rc={p.returncode}')
        threading.Thread(target=reader, daemon=True).start()
        return p

    def interrupt(self, name):
        p = self.procs.get(name)
        if p and p.poll() is None:
            self.log(f'Ctrl-C [{name}]')
            try:
                os.killpg(p.pid, signal.SIGINT)
            except ProcessLookupError:
                pass

    def action(self, name, fn, scenario_ok=False):
        if self.busy and not (scenario_ok and self.busy.startswith('scenario')):
            self.log(f'{name}: busy with {self.busy}')
            return

        owner = not self.busy
        if owner:
            self.busy = name

        def body():
            try:
                fn()
            except Exception as exc:     # every failure goes to the log, never a traceback dialog
                self.log(f'{name} FAILED: {exc}')
            finally:
                if owner:
                    self.busy = None
        threading.Thread(target=body, daemon=True).start()

    # ======================= setup terminals =======================
    def pidfile(self, key):
        return os.path.join(RUN_DIR, key + '.pgid')

    def term_pgid(self, key):
        try:
            pg = int(open(self.pidfile(key)).read().strip())
            os.killpg(pg, 0)
            return pg
        except (OSError, ValueError):
            return None

    def start_terminal(self, key):
        s = self.monitor.snapshot()
        g = s['graph']
        if g.get('vehicle'):
            self.log('REFUSED: vehicle nodes present: ' + ', '.join(g['vehicle']))
            return
        if key == 't1' and (g.get('sim') or g.get('autoware')):
            self.log('REFUSED: an Autoware stack is already running on this ROS domain')
            return
        if key in ('t2', 't3') and not g.get('sim'):
            self.log('REFUSED: start the planning simulator (T1) first')
            return
        if key == 't2' and g.get('yield_pid'):
            self.log('REFUSED: a yield node is already running (pid %s)' % g['yield_pid'])
            return
        if key == 't3' and g.get('generator'):
            self.log('REFUSED: the generator is already running')
            return
        if self.term_pgid(key):
            self.log(f'REFUSED: {key.upper()} already started by the panel')
            return
        lines = list(C.SOURCE_LINES)
        if key == 't1' and self.overlay.isChecked():
            lines.insert(2, C.ADAPI_OVERLAY)
        cmd = {'t1': C.T1, 't2': C.T2, 't3': C.T3}[key]
        script = ('trap true INT; echo $$ > ' + self.pidfile(key) + '; ' + '; '.join(lines) +
                  f'; echo "$ {cmd}"; {cmd}; echo; echo "[{key.upper()} exited]"; read -r -p "Enter closes" _')
        title = {'t1': 'T1 sim', 't2': 'T2 yield + supervisor', 't3': 'T3 generator'}[key]
        self.log(f'{key.upper()}: gnome-terminal: ' + cmd)
        subprocess.Popen(['gnome-terminal', '--title', title, '--', 'bash', '-c', script],
                         stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

    # ======================= prep =======================
    def do_reset(self):
        self.log('RESET: change_to_stop, initialize, sleep 3, clear_route, set_route_points')
        ok = [self.call_ok(C.STOP), self.call_ok(C.INIT)]
        time.sleep(3)
        ok += [self.call_ok(C.CLEAR), self.call_ok(C.ROUTE)]
        self.log('RESET ' + ('OK' if all(ok) else f'FAILED (per call: {ok})'))
        if not all(ok):
            raise RuntimeError('reset failed')

    def do_engage(self):
        end = time.monotonic() + 30
        while not self.monitor.snapshot()['auto_ok'] and time.monotonic() < end:
            time.sleep(0.5)
        for attempt in range(4):
            if self.call_ok(C.ENGAGE):
                return
            time.sleep(3)
        raise RuntimeError('engage failed')

    def do_confirm(self):
        ok = self.call_ok(C.CONFIRM)
        if ok and self.check:
            self.check.event('confirm_ok')

    def do_release(self):
        ok = self.call_ok(C.RELEASE)
        if self.check:
            self.check.event('release_ok' if ok else 'release_refused')

    # ======================= scenarios =======================
    def start_scenario(self, key):
        if self.busy:
            self.log(f'busy with {self.busy}')
            return
        label, letter = C.SCENARIOS[key][:2]
        self.info.setPlainText(C.doc_section(letter))
        self.busy = 'scenario ' + key
        self.stop_evt.clear()
        threading.Thread(target=self._scenario, args=(key,), daemon=True).start()

    def _scenario(self, key):
        label, _, dist, goal, confirm, kill = C.SCENARIOS[key]
        chk = self.check = K.CHECKS[key](key)
        self.log(f'===== SCENARIO {label} =====')
        try:
            self.do_reset()
            self.do_engage()
            if self.stop_evt.is_set():
                raise RuntimeError('stopped')
            if dist:
                p = self.spawn('waitdist', C.waitdist(dist))
                while p.poll() is None:
                    if self.stop_evt.wait(0.2):
                        self.interrupt('waitdist')
                        raise RuntimeError('stopped')
            gp = self.spawn('goal', goal)
            cp = self.spawn('confirm', C.CONFIRM_LOOP) if confirm else None
            settle_end = None
            while True:
                s = self.monitor.snapshot()
                if not s['lock'][0]:
                    self.log('SAFETY LOCK during the scenario: ' + s['lock'][1] + ' -> stopping the goal')
                    self.stop_evt.set()
                chk.sample(s)
                if kill and 'kill' not in chk.events and s['hb_mode'] == 'approaching' and finite(s['tau']) \
                        and s['tau'] <= 21.0:
                    pid = s['hb_pid']
                    chk.event('kill', pid=pid, tau=s['tau'])
                    self.log(f'g: heartbeat approaching, tau {s["tau"]:.1f} s -> kill -9 (pid {pid})')
                    self.run(C.KILL9, timeout=5)
                if cp is not None and cp.poll() == 0 and 'confirm_ok' not in chk.events:
                    chk.event('confirm_ok')
                if gp.poll() is not None and 'goal_end' not in chk.events:
                    chk.event('goal_end')
                    settle_end = time.monotonic() + (30 if key == 'g' else 25)
                if self.stop_evt.is_set():
                    self.interrupt('goal')
                    self.interrupt('confirm')
                    self.log(f'SCENARIO {label} STOPPED by the operator (no verdict)')
                    return
                if settle_end:
                    settled = (s['state'] in ('IDLE', None) and s['mo_state'] in ('IDLE', None)
                               and s['limit'] is None and key != 'g')
                    if settled:
                        chk.m.setdefault('settled', time.monotonic())
                    else:
                        chk.m.pop('settled', None)
                    if (settled and time.monotonic() - chk.m['settled'] > 4) or time.monotonic() > settle_end:
                        break
                time.sleep(0.1)
            self.interrupt('confirm')
            chk.finish()
            self.log(f'SCENARIO {label}: {chk.verdict()}')
            for ln in chk.lines():
                self.log('  ' + ln)
            if key == 'g':
                self.log('g: the node holds the stop; recover with "Watchdog recovery (5.2)"')
        except Exception as exc:
            self.log(f'SCENARIO {label} ABORTED: {exc}')
            for n in ('waitdist', 'goal', 'confirm'):
                self.interrupt(n)
        finally:
            if self.busy == 'scenario ' + key:
                self.busy = None

    def stop_scenario(self):
        self.stop_evt.set()
        for n in ('goal', 'confirm', 'waitdist'):
            self.interrupt(n)

    # ======================= operator: watchdog recovery =======================
    def recovery_clicked(self):
        if QtWidgets.QMessageBox.question(
                self, 'Watchdog recovery', 'Scene clear?\n\nThis runs MANUAL_RUN 5.2: STOP mode, reset_stop '
                '--confirm-scene-clear, restart the node, wait for its heartbeat, engage.') \
                != QtWidgets.QMessageBox.Yes:
            self.log('recovery cancelled')
            return
        self.action('recovery', self.do_recovery, scenario_ok=True)

    def do_recovery(self):
        self.log('RECOVERY 5.2')
        if not self.call_ok(C.STOP):
            raise RuntimeError('change_to_stop failed')
        rc, out = self.run(C.RESET_STOP, timeout=60, show=r'success|inhibited|sources|rror')
        if '"success": true' not in out:
            raise RuntimeError('reset_stop did not report success')
        pid0 = self.monitor.snapshot()['hb_pid']
        self.run(C.RESTART_NODE, timeout=5)
        self.log(f'waiting for a heartbeat with a new pid (old {pid0}) and a mode other than inhibited')
        end = time.monotonic() + 60
        while time.monotonic() < end:
            s = self.monitor.snapshot()
            if s['hb_pid'] and s['hb_pid'] != pid0 and s['hb_age'] is not None and s['hb_age'] < 0.5 \
                    and s['hb_mode'] != 'inhibited':
                break
            time.sleep(0.5)
        else:
            raise RuntimeError('no heartbeat from a restarted node within 60 s')
        time.sleep(1.5)
        s = self.monitor.snapshot()
        mv = s['maxv'] or {}
        self.log(f'  heartbeat pid {s["hb_pid"]} mode {s["hb_mode"]}; max_velocity {mv.get("v")} from {mv.get("sender")}')
        if mv.get('v') == 0 and 'emergency' in str(mv.get('sender')):
            raise RuntimeError('max_velocity still 0 from the yield node: not re-engaging')
        self.do_engage()
        self.log('RECOVERY done')

    # ======================= shutdown =======================
    def shutdown_clicked(self):
        if not self.args.script and QtWidgets.QMessageBox.question(
                self, 'Shutdown all', 'Run MANUAL_RUN section 6 (stop everything, leftover check, '
                'switch the repo back to feature/ev-classifier)?') != QtWidgets.QMessageBox.Yes:
            return
        self.stop_scenario()
        self.busy = 'shutdown'
        threading.Thread(target=self.do_shutdown, daemon=True).start()

    def _stop_terminal(self, key, wait_s):
        pg = self.term_pgid(key)
        if pg is None:
            self.log(f'{key.upper()}: not started by the panel (or gone); Ctrl-C it yourself if it runs')
            return
        self.log(f'{key.upper()}: Ctrl-C (SIGINT to process group {pg})')
        os.killpg(pg, signal.SIGINT)
        end = time.monotonic() + wait_s
        while time.monotonic() < end and self._group_busy(pg):
            time.sleep(0.5)
        for sig in (signal.SIGTERM, signal.SIGKILL):
            if self._group_busy(pg):
                self.log(f'{key.upper()}: still running, {sig.name}')
                for pid in self._group_pids(pg, children_only=True):
                    try:
                        os.kill(pid, sig)
                    except ProcessLookupError:
                        pass
                time.sleep(5)
        try:     # close the terminal window (its bash waits at "Enter closes")
            os.killpg(pg, signal.SIGHUP)
        except ProcessLookupError:
            pass
        os.remove(self.pidfile(key))

    @staticmethod
    def _group_pids(pg, children_only=False):
        """Processes of the terminal's session (the bash is the session leader, pid == sid)."""
        out = subprocess.run(['ps', '-eo', 'pid=,sid='], capture_output=True, text=True).stdout
        pids = []
        for ln in out.splitlines():
            pid, g = ln.split()
            if int(g) == pg and not (children_only and int(pid) == pg):
                pids.append(int(pid))
        return pids

    def _group_busy(self, pg):
        return bool(self._group_pids(pg, children_only=True))

    def do_shutdown(self):
        try:
            self.log('===== SHUTDOWN (section 6) =====')
            time.sleep(1)
            s = self.monitor.snapshot()
            last_state = s['state']
            if s['graph'].get('sim'):
                self.call_ok(C.STOP, guard=False)
            self._stop_terminal('t2', 20)
            if last_state not in (None, 'IDLE') and s['graph'].get('sim'):
                self.log(f'last yield state {last_state}: reset_stop')
                self.run(C.RESET_STOP, timeout=60, guard=False, show=r'success|inhibited|sources|rror')
            self._stop_terminal('t3', 15)
            self._stop_terminal('t1', 60)
            self.run(C.DAEMON_STOP, guard=False)
            rc, out = self.run(C.LEFTOVERS, guard=False)
            # MANUAL_RUN's grep also matches this panel ([f]ake_srm is in its path) and its parents: skip them
            mine = self._ancestors()
            left = [ln for ln in out.splitlines() if ln.strip() and int(ln.split()[0]) not in mine
                    and 'ev_test_panel' not in ln]
            if left:
                self.log('LEFTOVERS:\n  ' + '\n  '.join(left))
                holder = dict(evt=threading.Event(), yes=False)
                if self.args.script:
                    self.log('script mode: leftovers reported, not killed')
                else:
                    self.bridge.ask.emit(f'Kill these {len(left)} leftover processes?\n\n' + '\n'.join(left[:20]),
                                         holder)
                    holder['evt'].wait()
                if holder['yes']:
                    for ln in left:
                        pid = int(ln.split()[0])
                        try:
                            os.kill(pid, signal.SIGKILL)
                            self.log(f'  killed {pid}')
                        except ProcessLookupError:
                            pass
            else:
                self.log('leftover check: none')
            self.run(C.BACK_TO_BRANCH, guard=False)
            self.log('SHUTDOWN done')
        except Exception as exc:
            self.log(f'SHUTDOWN error: {exc}')
        finally:
            self.busy = None

    @staticmethod
    def _ancestors():
        pids, pid = set(), os.getpid()
        while pid > 1:
            pids.add(pid)
            try:
                with open(f'/proc/{pid}/stat') as f:
                    pid = int(f.read().rsplit(')', 1)[1].split()[1])
            except (OSError, ValueError, IndexError):
                break
        return pids

    def _ask_dialog(self, question, holder):
        holder['yes'] = QtWidgets.QMessageBox.question(self, 'Panel', question) == QtWidgets.QMessageBox.Yes
        holder['evt'].set()

    # ======================= refresh =======================
    def set_ind(self, name, color, text):
        light, val = self.ind[name]
        light.color(color)
        if val is not None:
            val.setText(text)

    def refresh(self):
        s = self.monitor.snapshot()
        ok, why = s['lock']
        self.lock_label.setText(('UNLOCKED: ' if ok else 'LOCKED: ') + why)
        self.lock_label.setStyleSheet('font-size:14px; font-weight:bold; padding:3px; color:white; background:'
                                      + (GREEN if ok else '#6d4c41'))
        g = s['graph']
        sim_ready = bool(g.get('sim') and g.get('map') and s['opmode'])
        hb_ok = s['hb_age'] is not None and s['hb_age'] < 1.0
        self.set_ind('ready_t1', GREEN if sim_ready else (YELLOW if g.get('sim') or self.term_pgid('t1') else GREY), '')
        self.set_ind('ready_t2', GREEN if hb_ok and ok else (YELLOW if g.get('yield_pid') or hb_ok else GREY), '')
        self.set_ind('ready_t3', GREEN if g.get('generator') else (YELLOW if self.term_pgid('t3') else GREY), '')
        self._indicators(s)
        self.brief.setText(self.monitor.brief(s))
        self._buttons(s, ok, sim_ready, hb_ok)
        if self.check:
            self.verdict.setText(f'{self.check.key}: {self.check.verdict() if not self.busy else "running"}')
            self.result.setPlainText('\n'.join(self.check.lines()))
        self.plot.update()

    def _buttons(self, s, ok, sim_ready, hb_ok):
        running = bool(self.busy and self.busy.startswith('scenario'))
        busy = bool(self.busy)
        g = s['graph']
        self.btn['t1'].setEnabled(not busy and not g.get('vehicle') and not g.get('autoware'))
        self.btn['t2'].setEnabled(not busy and sim_ready and not g.get('yield_pid'))
        self.btn['t3'].setEnabled(not busy and sim_ready and not g.get('generator'))
        ready = ok and hb_ok and g.get('generator')
        for k in ('reset', 'engage'):
            self.btn[k].setEnabled(ok and not busy)
        for k in C.SCENARIOS:
            self.btn['sc_' + k].setEnabled(bool(ready) and not busy)
        self.btn['op_release'].setEnabled(ok and s['mo_state'] == 'HOLD_CLEARANCE')
        for k in ('confirm', 'release'):
            self.btn[k].setEnabled(ok and (not busy or running))
        self.btn['recovery'].setEnabled(ok and (not busy or running))
        self.btn['stop'].setEnabled(running)
        self.btn['shutdown'].setEnabled(self.busy != 'shutdown')

    def _indicators(self, s):
        fb, ev, t = s['fb'], s['ev'], s['track'] or {}
        sc = self.busy[9:] if self.busy and self.busy.startswith('scenario') else None
        # ---- ambulance ----
        if s['goal_active']:
            self.set_ind('spawned', GREEN, f'yes — scenario {sc or "(external goal)"}, station {t.get("station", "–")}')
        else:
            self.set_ind('spawned', GREY, 'no')
        if fb:
            v = fb['ambulance_speed_mps']
            self.set_ind('amb speed', GREEN, f'{v:.1f} m/s ({v * MPH:.1f} mph), heading {fb["ambulance_heading_deg"]:.0f}°')
            rel = ('oncoming' if s['cls'] in ('ONCOMING', 'WRONG_WAY') else 'behind' if fb['gap_m'] > 0 else 'ahead')
            self.set_ind('gap', GREEN, f'gap {fb["gap_m"]:+.1f} m, distance {fb["distance_m"]:.1f} m — {rel}'
                         + (' (passed)' if fb['passed'] else ''))
            lat = t.get('d_lat_m')
            if not finite(lat) and sc:
                lat = C.lateral_of(C.SCENARIOS[sc][3])
            self.set_ind('position', GREEN, f'x {fb["ambulance_x"]:.1f}, y {fb["ambulance_y"]:.1f}; lane offset '
                         f'{fmt(lat, 2, " m")}')
        else:
            for n in ('amb speed', 'gap', 'position'):
                self.set_ind(n, GREY, '–')
        # ---- V2X ----
        for k, name in (('bsm', 'BSM'), ('srm', 'SRM')):
            age = s['ages'][k]
            if age is None:
                self.set_ind(name, GREY, 'never received')
            else:
                col = GREEN if age <= 1.0 else (RED if s['goal_active'] else GREY)
                self.set_ind(name, col, f'{s["rates"][k]:.1f} Hz, last {age:.1f} s ago')
        inputs = t.get('inputs') or {}
        if t:
            act = inputs.get('active')
            q = ((inputs.get('sources') or {}).get(act) or {}).get('quality') or {}
            qs = ', '.join(f'{k}={v}' for k, v in q.items()) if isinstance(q, dict) else str(q)
            self.set_ind('source', GREEN, f'{t.get("station")}: {act} (primary {inputs.get("primary")}); '
                         f'velocity {t.get("velocity_source")}; {qs}')
        else:
            self.set_ind('source', GREY, 'no track')
        rej = ev.get('rejected_srm')
        nrej = rej if isinstance(rej, int) else (sum(rej.values()) if isinstance(rej, dict) else 0)
        self.set_ind('rejected', YELLOW if nrej else (GREEN if s['status'] else GREY),
                     f'{rej}; last: {ev.get("last_rejected") or "–"}')
        lm = ev.get('latency_monitor') or {}
        self.set_ind('latency', GREEN if lm.get('samples') else GREY,
                     f'p50 {fmt(lm.get("p50_s"), 3, " s")}, p95 {fmt(lm.get("p95_s"), 3, " s")} '
                     f'({lm.get("samples", 0)} samples)')
        flags = [f for tr in s['tracks'] for f in (tr.get('flags') or []) if 'conflict' in str(f) or 'mismatch' in str(f)]
        unrel = [tr.get('station') for tr in s['tracks'] if tr.get('unreliable')]
        self.set_ind('conflict', RED if unrel else YELLOW if flags else (GREEN if t else GREY),
                     f'unreliable: {unrel or "no"}; flags: {sorted(set(map(str, flags))) or "none"}')
        amb = ev.get('ambiguous_clusters')
        rot = ev.get('rotation_warning')
        self.set_ind('ambiguity', YELLOW if amb or rot else (GREEN if s['status'] else GREY),
                     f'clusters: {amb or "none"}; rotation: {rot or "none"}')
        # ---- decision ----
        self.set_ind('class', GREEN if s['cls'] else GREY, f'{s["cls"] or "–"}' +
                     (f'  ({t.get("response")})' if t.get('response') else ''))
        tau, trig = s['tau'], s['trigger_time']
        if finite(tau) and finite(trig) and tau > 0:
            self.tau_bar.setValue(int(min(100, 100 * trig / tau)))
            self.set_ind('tau', RED if tau <= trig else YELLOW if tau <= 2 * trig else GREEN,
                         f'{tau:.1f} s   (trigger {trig:g} s)')
        else:
            self.tau_bar.setValue(0)
            self.set_ind('tau', GREY, '–' + (f'   (trigger {trig:g} s)' if finite(trig) else ''))
        st = s['state']
        col = GREY if st is None else GREEN if st == 'IDLE' else RED if st in ('ERROR', 'FALLBACK_STOP') else YELLOW
        self.set_ind('yield state', col, st or '–')
        mo = s['mo_state']
        self.set_ind('Move Over', GREY if not mo else GREEN if mo == 'IDLE' else YELLOW,
                     f'{mo or "–"}; clearance {fmt(s["clearance"], 2, " m")}')
        odd = ev.get('odd_warning')
        self.set_ind('ODD', YELLOW if odd else (GREEN if s['status'] else GREY), odd or 'ok')
        # ---- ego ----
        v = s['ego_v']
        self.set_ind('ego speed', GREEN if finite(v) else GREY,
                     f'{v:.1f} m/s ({v * MPH:.1f} mph)' if finite(v) else '–')
        self.set_ind('op mode', GREEN if s['opmode'] == 'AUTONOMOUS' else YELLOW if s['opmode'] else GREY,
                     f'{s["opmode"] or "–"}' + (' (autonomous available)' if s['auto_ok'] else ''))
        mv = s['maxv'] or {}
        lim = s['limit']
        self.set_ind('our limit', YELLOW if lim is not None else (GREEN if s['status'] else GREY),
                     f'{fmt(lim, 1, " m/s")} src {s["limit_src"] or "–"}; max_velocity {fmt(mv.get("v"), 1)} '
                     f'from {mv.get("sender") or "–"}')
        ours = [x for x in s['stopped_sources'] if x in (OWN_SOURCE, WATCHDOG_SOURCE)]
        self.set_ind('stopped by', RED if ours else GREEN if s['raw'].get('stopped') else GREY,
                     f'{", ".join(ours) or "not by us"}; all: {s["stopped_sources"] or "none"}')
        lat = s['lateral']
        self.set_ind('lateral offset', YELLOW if finite(lat) and abs(lat) > 0.01 else GREEN if finite(lat) else GREY,
                     f'{fmt(lat, 2, " m")} (+ = left)')
        ft = ' | '.join(f['detail'] for f in s['factors'] if f.get('detail'))
        self.set_ind('factor', YELLOW if ft else GREY, ft or 'none')
        # ---- safety ----
        hb_age = s['hb_age']
        if hb_age is None:
            self.set_ind('heartbeat', RED if s['graph'].get('sim') else GREY, 'missing')
        else:
            self.set_ind('heartbeat', GREEN if hb_age < 0.5 else RED,
                         f'{s["hb_mode"]}, age {hb_age:.1f} s, pid {s["hb_pid"]}'
                         + (', watchdog stop adopted' if (s['hb'] or {}).get('watchdog_stop_adopted') else ''))
        sup = s['sup']
        if sup is None:
            self.set_ind('supervisor', GREY, 'no status')
        else:
            self.set_ind('supervisor', RED if sup.get('alarm') else YELLOW if sup.get('level') not in ('OK', None)
                         else GREEN, f'alarm {sup.get("alarm")}, {sup.get("level")}: {sup.get("message")}')
        wd = WATCHDOG_SOURCE in s['stopped_sources']
        self.set_ind('watchdog stop', RED if wd else GREEN if s['raw'].get('stopped') else GREY,
                     'ACTIVE' if wd else 'not active')
        m = s['mrm']
        self.set_ind('MRM', GREY if m is None else GREEN if m == 'NORMAL' else RED, m or '–')
        g = s['graph']
        bpp_age = s['ages']['bpp']
        if not g.get('sim'):
            self.set_ind('planner', GREY, 'sim not running')
        elif not g.get('bpp'):
            self.set_ind('planner', RED, 'behavior_path_planner node MISSING (crashed?)')
        else:
            fresh = bpp_age is not None and bpp_age < 2.0
            self.set_ind('planner', GREEN if fresh else YELLOW,
                         'behavior_path_planner up, ' + (f'path {bpp_age:.1f} s ago' if bpp_age is not None
                                                         else 'no path yet'))

    # ======================= script (test hook) =======================
    def _wait(self, cond, timeout, what):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if cond(self.monitor.snapshot()):
                return True
            time.sleep(0.5)
        self.log(f'script: timeout waiting for {what}')
        return False

    def _shot(self, tag):
        if self.args.shots:
            os.makedirs(self.args.shots, exist_ok=True)
            QtCore.QMetaObject.invokeMethod(self, '_grab', QtCore.Qt.QueuedConnection, QtCore.Q_ARG(str, tag))

    @QtCore.pyqtSlot(str)
    def _grab(self, tag):
        self.grab().save(os.path.join(self.args.shots, time.strftime('%H%M%S_') + tag + '.png'))

    def _click(self, key):
        QtCore.QMetaObject.invokeMethod(self.btn[key], 'click', QtCore.Qt.QueuedConnection)

    def _script(self):
        time.sleep(3)
        for step in self.args.script.split(','):
            self.log(f'script: {step}')
            if step == 'start':
                self._click('t1')
                self._wait(lambda s: s['graph'].get('sim') and s['graph'].get('map') and s['opmode'], 180, 'sim')
                time.sleep(20)
                self._click('t2')
                self._wait(lambda s: s['hb_age'] is not None and s['hb_age'] < 1, 90, 'heartbeat')
                self._click('t3')
                self._wait(lambda s: s['graph'].get('generator'), 60, 'generator')
                self._wait(lambda s: s['lock'][0], 30, 'lock')
                time.sleep(2)
                self._shot('ready')
            elif step in C.SCENARIOS:
                self._click('sc_' + step)
                time.sleep(2)
                if not self.busy:
                    self.log(f'script: scenario {step} did not start (button disabled?)')
                n = 0
                while self.busy:
                    time.sleep(1)
                    n += 1
                    if n % 15 == 0:
                        self._shot(step)
                self._shot(step + '_done')
                time.sleep(3)
            elif step == 'shutdown':
                self._click('shutdown')
                time.sleep(2)
                while self.busy:
                    time.sleep(1)
        time.sleep(2)
        QtCore.QMetaObject.invokeMethod(self, 'close', QtCore.Qt.QueuedConnection)

    def closeEvent(self, e):
        self.stop_scenario()
        self.monitor.shutdown()
        e.accept()


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--script', help='test hook: comma list of start, a..g/d1/d2/f1/f2, shutdown')
    ap.add_argument('--shots', help='screenshot directory for --script')
    args = ap.parse_args()
    faulthandler.enable()
    if os.environ.get('ROS_DOMAIN_ID', '0') != '0':
        print('ROS_DOMAIN_ID must be 0 (the sim domain of MANUAL_RUN.md)')
        return 1
    app = QtWidgets.QApplication(sys.argv)
    font = app.font()
    font.setPointSize(9)
    app.setFont(font)
    w = Panel(args)
    w.show()
    signal.signal(signal.SIGINT, lambda *_: app.quit())
    tick = QtCore.QTimer()
    tick.timeout.connect(lambda: None)    # lets Python handle Ctrl-C
    tick.start(300)
    rc = app.exec_()
    print(f'panel exit {rc}', flush=True)
    return rc


if __name__ == '__main__':
    sys.exit(main())
