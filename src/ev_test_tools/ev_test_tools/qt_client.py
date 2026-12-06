"""SIM ONLY. PyQt thin client of ev_test_runner (same backend as the RViz panel).

It subscribes to /ev_test/status and /ev_test/scenarios and calls the /ev_test/* services;
all logic (lock, commands, scenarios, PASS/FAIL) is in the backend. Extras over the RViz
panel: Start Sim, Shutdown all (incl. the sim), Kill leftovers, the 60 s plot."""
import collections
import json
import sys
import threading
import time

import rclpy
from PyQt5 import QtCore, QtGui, QtWidgets
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger

COLORS = dict(grey='#9e9e9e', green='#2e7d32', yellow='#f9a825', red='#c62828')
LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
BACKEND_CMD = 'ros2 launch ev_test_tools ev_test_runner.launch.py'


class Light(QtWidgets.QLabel):
    def __init__(self, size=14):
        super().__init__()
        self.size = size
        self.setFixedSize(size, size)
        self.color('grey')

    def color(self, c):
        self.setStyleSheet(f'background:{COLORS.get(c, c)}; border-radius:{self.size // 2}px; border:1px solid #555;')


class Plot(QtWidgets.QWidget):
    SERIES = (('ego speed m/s', 'ego_v', '#1565c0'), ('ambulance gap m', 'gap', '#6a1b9a'), ('tau s', 'tau', '#ef6c00'))

    def __init__(self):
        super().__init__()
        self.hist = collections.deque(maxlen=1000)
        self.setMinimumHeight(150)

    def add(self, plot):
        self.hist.append((time.monotonic(), plot or {}))

    def paintEvent(self, _):
        p = QtGui.QPainter(self)
        p.setRenderHint(QtGui.QPainter.Antialiasing)
        w, h = self.width(), self.height()
        p.fillRect(0, 0, w, h, QtGui.QColor('#fafafa'))
        now = time.monotonic()
        strip, left = h / len(self.SERIES), 48
        for i, (name, key, col) in enumerate(self.SERIES):
            y0 = i * strip
            vals = [(t, d[key]) for t, d in self.hist if now - t <= 60 and isinstance(d.get(key), (int, float))]
            p.setPen(QtGui.QColor('#ddd'))
            p.drawLine(left, int(y0 + strip - 1), w, int(y0 + strip - 1))
            p.setPen(QtGui.QColor(col))
            p.drawText(left + 4, int(y0 + 12), name)
            if not vals:
                continue
            lo, hi = min(v for _, v in vals), max(v for _, v in vals)
            if key == 'ego_v':
                lo, hi = 0.0, max(hi, 12.0)
            if hi - lo < 1e-6:
                lo, hi = lo - 1, hi + 1
            p.setPen(QtGui.QColor('#555'))
            p.drawText(2, int(y0 + 12), f'{hi:.0f}')
            p.drawText(2, int(y0 + strip - 3), f'{lo:.0f}')
            p.setPen(QtGui.QPen(QtGui.QColor(col), 2))
            pts = [QtCore.QPointF(left + (w - left) * (1 - (now - t) / 60.0),
                                  y0 + strip - 4 - (v - lo) / (hi - lo) * (strip - 16)) for t, v in vals]
            for a, b in zip(pts, pts[1:]):
                p.drawLine(a, b)
        p.end()


class Client(QtCore.QObject):
    result = QtCore.pyqtSignal(str)

    def __init__(self):
        super().__init__()
        rclpy.init()
        self.node = rclpy.create_node('ev_test_qt_panel')
        self.lock = threading.Lock()
        self.status, self.status_t, self.scen = None, None, None
        self.node.create_subscription(String, '/ev_test/status', self._status, LATCHED)
        self.node.create_subscription(String, '/ev_test/scenarios', self._scen, LATCHED)
        self.clients = {}
        self.ex = SingleThreadedExecutor()
        self.ex.add_node(self.node)
        threading.Thread(target=self._spin, daemon=True).start()

    def _spin(self):
        try:
            self.ex.spin()
        except Exception:
            pass

    def _status(self, m):
        with self.lock:
            self.status, self.status_t = json.loads(m.data), time.monotonic()

    def _scen(self, m):
        with self.lock:
            self.scen = json.loads(m.data)

    def get(self):
        with self.lock:
            age = None if self.status_t is None else time.monotonic() - self.status_t
            return self.status, age, self.scen

    def call(self, name):
        cli = self.clients.get(name)
        if cli is None:
            cli = self.clients[name] = self.node.create_client(Trigger, '/ev_test/' + name)
        if not cli.service_is_ready():
            self.result.emit(f'{name}: backend not available ({BACKEND_CMD})')
            return
        fut = cli.call_async(Trigger.Request())
        fut.add_done_callback(lambda f: self.result.emit(
            f'{name}: {"accepted" if f.result().success else "REFUSED"}: {f.result().message}'))

    def shutdown(self):
        try:
            self.ex.shutdown()
            self.node.destroy_node()
            rclpy.shutdown()
        except Exception:
            pass


class Panel(QtWidgets.QMainWindow):
    def __init__(self):
        super().__init__()
        self.client = Client()
        self.client.result.connect(self._result)
        self.selected = None
        self.log_seq = -1
        self.setWindowTitle('EV classifier test panel (PyQt client)  —  SIM ONLY')
        self._build()
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self.refresh)
        self.timer.start(250)

    def _build(self):
        central = QtWidgets.QWidget()
        root = QtWidgets.QVBoxLayout(central)
        banner = QtWidgets.QLabel('SIM ONLY — planning simulator test panel. Never use on the vehicle.')
        banner.setAlignment(QtCore.Qt.AlignCenter)
        banner.setStyleSheet('background:#b71c1c; color:white; font-size:20px; font-weight:bold; padding:5px;')
        root.addWidget(banner)
        self.lock_label = QtWidgets.QLabel()
        root.addWidget(self.lock_label)
        self.boxes = QtWidgets.QHBoxLayout()
        root.addLayout(self.boxes)
        self.ind = {}
        mid = QtWidgets.QHBoxLayout()
        bcol = QtWidgets.QVBoxLayout()
        self.btn = {}

        def group(title):
            g = QtWidgets.QGroupBox(title)
            lay = QtWidgets.QVBoxLayout(g)
            lay.setSpacing(3)
            bcol.addWidget(g)
            return lay

        def button(lay, key, text, fn=None, light=None):
            row = QtWidgets.QHBoxLayout()
            b = QtWidgets.QPushButton(text)
            b.setMinimumHeight(26)
            b.clicked.connect(fn or (lambda _, k=key: self.client.call(k)))
            row.addWidget(b, 1)
            if light:
                lt = Light(16)
                row.addWidget(lt)
                self.ind['ready_' + light] = lt
            lay.addLayout(row)
            self.btn[key] = b
            return b

        lay = group('1. Setup')
        button(lay, 'start_sim', 'Start Sim (T1)', self._start_sim, 'sim')
        self.overlay = QtWidgets.QCheckBox('T1 with the AD API overlay')
        lay.addWidget(self.overlay)
        button(lay, 'start_yield', 'Start Yield + Supervisor (T2)', light='yield_node')
        button(lay, 'start_generator', 'Start Generator (T3)', light='generator')
        lay = group('2. Prep')
        button(lay, 'reset', 'Reset (pose + route)')
        button(lay, 'engage', 'Engage')
        lay = group('3. Scenarios (one at a time)')
        self.scen_lay = lay
        button(lay, 'run_all', 'Run all (a … g)').setStyleSheet('font-weight:bold;')
        button(lay, 'operator_release', 'Operator release (f, partly blocking)')
        lay = group('4. Operator')
        button(lay, 'confirm_resume', 'Confirm resume')
        button(lay, 'release_yield', 'Release yield')
        button(lay, 'watchdog_recovery', 'Watchdog recovery (5.2)', self._recovery)
        lay = group('5. Stop')
        button(lay, 'stop', 'Stop scenario (Ctrl-C the goal)').setStyleSheet('background:#ffcc80; font-weight:bold;')
        button(lay, 'shutdown', 'Shutdown (all except the sim)', lambda: self._confirm(
            'shutdown', 'Stop the yield node, supervisor and generator (the sim stays)?'))
        button(lay, 'shutdown_all', 'Shutdown all (section 6, incl. sim)', lambda: self._confirm(
            'shutdown_all', 'Run MANUAL_RUN section 6 (stop everything, leftover check, switch the repo back '
            'to feature/ev-classifier)?')).setStyleSheet('background:#ef9a9a; font-weight:bold;')
        button(lay, 'kill_leftovers', 'Kill leftovers', self._kill_leftovers)
        bcol.addStretch(1)
        wrap = QtWidgets.QWidget()
        wrap.setLayout(bcol)
        scroll = QtWidgets.QScrollArea()
        scroll.setWidget(wrap)
        scroll.setWidgetResizable(True)
        scroll.setHorizontalScrollBarPolicy(QtCore.Qt.ScrollBarAlwaysOff)
        scroll.setFixedWidth(330)
        mid.addWidget(scroll)
        right = QtWidgets.QVBoxLayout()
        self.brief = QtWidgets.QLabel('no status')
        self.brief.setStyleSheet('font-family:monospace; background:#263238; color:#e0f2f1; padding:4px;')
        right.addWidget(self.brief)
        split = QtWidgets.QHBoxLayout()
        lv = QtWidgets.QVBoxLayout()
        self.scen_combo = QtWidgets.QComboBox()
        self.scen_combo.currentIndexChanged.connect(self._show_section)
        lv.addWidget(self.scen_combo)
        self.info = QtWidgets.QPlainTextEdit()
        self.info.setReadOnly(True)
        lv.addWidget(self.info)
        rv = QtWidgets.QVBoxLayout()
        self.verdict = QtWidgets.QLabel('')
        self.verdict.setStyleSheet('font-size:16px; font-weight:bold;')
        rv.addWidget(self.verdict)
        self.result = QtWidgets.QPlainTextEdit()
        self.result.setReadOnly(True)
        self.result.setStyleSheet('font-family:monospace;')
        rv.addWidget(self.result)
        split.addLayout(lv, 3)
        split.addLayout(rv, 2)
        right.addLayout(split, 3)
        self.plot = Plot()
        right.addWidget(self.plot, 1)
        self.logbox = QtWidgets.QPlainTextEdit()
        self.logbox.setReadOnly(True)
        self.logbox.setStyleSheet('font-family:monospace; font-size:11px;')
        right.addWidget(self.logbox, 2)
        mid.addLayout(right, 1)
        root.addLayout(mid, 1)
        self.setCentralWidget(central)
        screen = QtWidgets.QApplication.primaryScreen().availableGeometry()
        self.resize(min(1700, screen.width()), min(1050, screen.height()))

    # ---------------- actions
    def _start_sim(self):
        self.client.call('start_sim_adapi' if self.overlay.isChecked() else 'start_sim')

    def _confirm(self, name, text):
        if QtWidgets.QMessageBox.question(self, 'Confirm', text) == QtWidgets.QMessageBox.Yes:
            self.client.call(name)

    def _recovery(self):
        if QtWidgets.QMessageBox.question(
                self, 'Watchdog recovery', 'Scene clear?\n\nThis runs MANUAL_RUN 5.2: STOP mode, reset_stop '
                '--confirm-scene-clear, restart the node, wait for its heartbeat, engage.') \
                == QtWidgets.QMessageBox.Yes:
            self.client.call('watchdog_recovery')

    def _kill_leftovers(self):
        st, _, _ = self.client.get()
        left = (st or {}).get('runner', {}).get('leftovers') or []
        if not left:
            self._result('no leftovers listed by the last shutdown')
            return
        if QtWidgets.QMessageBox.question(self, 'Kill leftovers', f'Kill these {len(left)} processes?\n\n'
                                          + '\n'.join(left[:20])) == QtWidgets.QMessageBox.Yes:
            self.client.call('kill_leftovers')

    def _result(self, text):
        self.logbox.appendPlainText(time.strftime('%H:%M:%S ') + '[panel] ' + text)

    def _show_section(self):
        _, _, scen = self.client.get()
        key = self.scen_combo.currentData()
        if scen and key in scen['scenarios']:
            self.info.setPlainText(scen['scenarios'][key]['section'])

    # ---------------- refresh
    def _ensure_layout(self, st, scen):
        if scen and self.scen_combo.count() == 0:
            for k in scen['order']:
                self.scen_combo.addItem(scen['scenarios'][k]['label'], k)
                b = QtWidgets.QPushButton(scen['scenarios'][k]['label'])
                b.setMinimumHeight(26)
                b.setStyleSheet('text-align:left; padding-left:6px;')
                b.clicked.connect(lambda _, kk=k: (self._select(kk), self.client.call('run_' + kk)))
                self.scen_lay.insertWidget(self.scen_lay.count() - 2, b)
                self.btn['run_' + k] = b
        if st and not self.ind.get('groups_built'):
            for g in st['indicators']:
                box = QtWidgets.QGroupBox(g['title'])
                box.setStyleSheet('QGroupBox{font-weight:bold;}')
                grid = QtWidgets.QGridLayout(box)
                for r, it in enumerate(g['items']):
                    lt, val = Light(), QtWidgets.QLabel('–')
                    val.setWordWrap(True)
                    if it['name'] in ('yield state', 'tau'):
                        val.setStyleSheet('font-size:18px; font-weight:bold;')
                    grid.addWidget(lt, r * 2, 0)
                    grid.addWidget(QtWidgets.QLabel(it['name']), r * 2, 1)
                    grid.addWidget(val, r * 2, 2)
                    if it['name'] == 'tau':
                        self.tau_bar = QtWidgets.QProgressBar()
                        self.tau_bar.setRange(0, 100)
                        self.tau_bar.setMaximumHeight(12)
                        self.tau_bar.setTextVisible(False)
                        grid.addWidget(self.tau_bar, r * 2 + 1, 1, 1, 2)
                    self.ind[(g['title'], it['name'])] = (lt, val)
                grid.setColumnStretch(2, 1)
                self.boxes.addWidget(box, 1)
            self.ind['groups_built'] = True

    def _select(self, key):
        i = self.scen_combo.findData(key)
        if i >= 0:
            self.scen_combo.setCurrentIndex(i)

    def refresh(self):
        st, age, scen = self.client.get()
        self._ensure_layout(st, scen)
        if st is None or age is None or age > 2.0:
            self.lock_label.setText(f'BACKEND NOT RUNNING — start it: {BACKEND_CMD}')
            self.lock_label.setStyleSheet('font-weight:bold; padding:3px; color:white; background:#424242;')
            for b in self.btn.values():
                b.setEnabled(False)
            return
        ok = st['lock']['ok']
        self.lock_label.setText(('UNLOCKED: ' if ok else 'LOCKED: ') + st['lock']['reason'])
        self.lock_label.setStyleSheet('font-weight:bold; padding:3px; color:white; background:'
                                      + (COLORS['green'] if ok else '#6d4c41'))
        for g in st['indicators']:
            for it in g['items']:
                w = self.ind.get((g['title'], it['name']))
                if w:
                    w[0].color(it['color'])
                    w[1].setText(it['text'])
        if hasattr(self, 'tau_bar'):
            self.tau_bar.setValue(st['big']['tau_bar'])
        rd = st['ready']
        for k in ('sim', 'yield_node', 'generator'):
            if 'ready_' + k in self.ind:
                self.ind['ready_' + k].color('green' if rd[k] else 'grey')
        en = st['enabled']
        for k, b in self.btn.items():
            b.setEnabled(bool(en.get(k, False)))
        self.btn['shutdown_all'].setEnabled(en.get('shutdown_all', True))
        self.btn['kill_leftovers'].setEnabled(bool(st['runner']['leftovers']) and en.get('kill_leftovers', False))
        self.brief.setText(st['brief'])
        r = st['runner']
        if r['scenario'] and (r['busy'] or '').startswith('scenario') and self.scen_combo.currentData() != r['scenario']:
            self._select(r['scenario'])
        head = f'{r["scenario_label"] or "–"}: {r["verdict"] or ""}'
        if r['busy']:
            head += f'   [{r["busy"]}: {r["step"]}]'
        if r['run_all']:
            head += f'   Run all {r["run_all"]["index"] + 1}/{len(r["run_all"]["keys"])}'
        self.verdict.setText(head)
        self.result.setPlainText('\n'.join(r['check_lines']) + '\n\nresults: ' +
                                 ', '.join(f'{k}={v}' for k, v in r['results'].items()))
        if r['log_seq'] != self.log_seq:
            self.log_seq = r['log_seq']
            sb = self.logbox.verticalScrollBar()
            at_end = sb.value() == sb.maximum()
            self.logbox.setPlainText('\n'.join(r['log']))
            if at_end:
                sb.setValue(sb.maximum())
        self.plot.add(st['plot'])
        self.plot.update()

    def closeEvent(self, e):
        self.client.shutdown()
        e.accept()


def main():
    app = QtWidgets.QApplication(sys.argv)
    font = app.font()
    font.setPointSize(9)
    app.setFont(font)
    w = Panel()
    w.show()
    import signal
    signal.signal(signal.SIGINT, lambda *_: app.quit())
    tick = QtCore.QTimer()
    tick.timeout.connect(lambda: None)
    tick.start(300)
    return app.exec_()


if __name__ == '__main__':
    sys.exit(main())
