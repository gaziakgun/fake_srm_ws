"""Shared isolated-test Qt client. Contains no simulation runner or production clients."""
import argparse
from dataclasses import asdict
import json
import os
import secrets
import sys
import threading
import time

from PyQt5 import QtCore, QtWidgets
import rclpy
from rclpy.context import Context
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from std_msgs.msg import String
from std_srvs.srv import Trigger
from fake_srm_interfaces.action import SimulateEmergencyApproach
from . import policy as P
from .model import Config, PRESETS
from .backend import LATCHED
from .delivery import OperatingProfile, MODES


class Client:
    def __init__(self, domain, station=None):
        from .simulator_delivery import station_id
        chosen_station = station_id(station) if station is not None else 4026531840+secrets.randbelow(268435456)
        self.context = Context()
        self.context.init(args=[], domain_id=domain)
        self.node = Node('vehicle_test_panel', context=self.context, enable_rosout=False,
                         start_parameter_services=False, use_global_arguments=False)
        self.action = ActionClient(self.node, SimulateEmergencyApproach, P.ACTION)
        self.clear_client = self.node.create_client(Trigger, P.CLEAR)
        self.lease_pub = self.node.create_publisher(String, P.LEASE, 10)
        self.station = chosen_station
        self.lock = threading.RLock()
        self.status, self.receipt, self.handle, self.pending = {}, -float('inf'), None, False
        self.message, self.closing, self.cancel_pending = '', False, False
        self.node.create_subscription(String, P.STATUS, self.on_status, LATCHED)
        self.node.create_timer(.5, self.lease)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()

    def lease(self):
        self.lease_pub.publish(String(data=str(self.station)))

    def on_status(self, msg):
        with self.lock:
            self.status, self.receipt = json.loads(msg.data), time.monotonic()

    def start(self, c):
        with self.lock:
            OperatingProfile(c.operating_mode).require_enabled()
            c.validate()
            if time.monotonic()-self.receipt >= 2. or self.status.get('mode') != c.operating_mode:
                raise ValueError('A fresh backend matching the selected operating profile is required')
            if self.pending or self.handle:
                raise ValueError('A scenario request is already pending/active')
            if not self.action.server_is_ready():
                raise ValueError('Shadow generator action server unavailable')
            self.pending = True
            self.cancel_pending = False
            goal = SimulateEmergencyApproach.Goal()
            goal.scenario, goal.requestor_id = c.scenario, c.station_id
            goal.initial_gap_m, goal.ambulance_speed_mps = c.gap_m, c.speed_mps
            goal.lateral_offset_m, goal.publish_rate_hz = c.lateral_m, c.rate_hz
            goal.max_duration_s, goal.pass_distance_m = c.duration_s, c.pass_m
            goal.bsm_accuracy_m, goal.response_type = c.accuracy_m, c.response_type
            goal.siren_off, goal.output_format, goal.path_lanelets = not c.siren, c.output_format, c.target_lanelet
            self.action.send_goal_async(goal).add_done_callback(self.accepted)

    def accepted(self, future):
        with self.lock:
            self.pending = False
            try:
                handle = future.result()
                if not handle.accepted:
                    self.message = 'Scenario rejected; read backend reason below.'
                    return
                self.handle = handle
                if self.closing or self.cancel_pending:
                    handle.cancel_goal_async()
                self.cancel_pending = False
                handle.get_result_async().add_done_callback(self.finished)
            except Exception as exc:
                self.message = str(exc)

    def finished(self, future):
        with self.lock:
            try:
                self.message = future.result().result.message
            except Exception as exc:
                self.message = str(exc)
            self.handle = None

    def cancel(self):
        with self.lock:
            if self.handle:
                self.handle.cancel_goal_async()
                self.message = 'Cancellation requested; waiting for backend confirmation.'
            elif self.pending:
                self.cancel_pending = True  # cancel this request as soon as it is accepted
            else:
                self.message = 'No active action.'

    def clear(self):
        if self.clear_client.service_is_ready():
            self.clear_client.call_async(Trigger.Request())

    def close(self):
        self.closing = True
        self.cancel()
        # Cancellation gets a bounded opportunity to complete; lease expiry is a backstop.
        deadline = time.monotonic()+1.
        while (self.handle or self.pending) and time.monotonic() < deadline:
            time.sleep(.02)
        self.executor.shutdown(timeout_sec=2.)
        self.node.destroy_node()
        self.context.shutdown()


class Window(QtWidgets.QWidget):
    def __init__(self, client):
        super().__init__()
        self.client = client
        self.setWindowTitle('V2X Vehicle Test Panel — ACTIVE INTERFACE DISABLED')
        self.resize(1050, 850)
        layout = QtWidgets.QVBoxLayout(self)
        title = QtWidgets.QLabel('ISOLATED TEST • SYNTHETIC OBSERVATIONS • NO VEHICLE COMMANDS')
        title.setStyleSheet('background:#542078;color:white;padding:10px;font-weight:bold')
        layout.addWidget(title)
        self.vehicle = QtWidgets.QLabel('Waiting for isolated backend…')
        self.vehicle.setWordWrap(True)
        layout.addWidget(self.vehicle)
        form = QtWidgets.QFormLayout()
        self.operating_mode = QtWidgets.QComboBox()
        self.operating_mode.addItems(MODES)
        self.operating_mode.currentIndexChanged.connect(self.refresh)
        form.addRow('Operating profile (active vehicle interface disabled)', self.operating_mode)
        self.scenario = QtWidgets.QComboBox()
        for name in PRESETS:
            self.scenario.addItem(name.replace('_', ' ').title(), name)
        form.addRow('Scenario', self.scenario)
        self.numbers = {}
        for key, label, lo, hi, default in [
            ('gap_m', 'Initial longitudinal gap (m)', .1, 1500, 375),
            ('speed_mps', 'EV speed (m/s)', 0, 55, 15),
            ('lateral_m', 'Lateral offset: +left (m)', -10, 10, 0),
            ('rate_hz', 'Publication rate (Hz)', 1, 50, 10),
            ('duration_s', 'Maximum duration (s)', .1, 300, 120),
            ('pass_m', 'Pass distance (m)', 0, 1000, 200),
            ('accuracy_m', 'BSM accuracy, one sigma (m)', .05, 12.7, .3)]:
            box = QtWidgets.QDoubleSpinBox()
            box.setRange(lo, hi)
            box.setDecimals(2)
            box.setValue(default)
            self.numbers[key] = box
            form.addRow(label, box)
        self.mph = QtWidgets.QDoubleSpinBox()
        self.mph.setRange(0, 55*2.2369362921)
        self.mph.setDecimals(2)
        self.mph.setValue(15*2.2369362921)
        self.numbers['speed_mps'].valueChanged.connect(self.from_mps)
        self.mph.valueChanged.connect(self.from_mph)
        form.addRow('EV speed (mph)', self.mph)
        self.response = QtWidgets.QComboBox()
        from fake_srm_generator.goal_check import RESPONSE_TYPES
        self.response.addItems(RESPONSE_TYPES)
        self.response.setCurrentText('emergency')
        form.addRow('Emergency response type', self.response)
        self.siren = QtWidgets.QCheckBox('Siren active (lightbar remains active)')
        self.siren.setChecked(True)
        form.addRow(self.siren)
        self.format = QtWidgets.QComboBox()
        self.format.addItems(['both', 'srm', 'bsm'])
        form.addRow('Message format', self.format)
        self.path = QtWidgets.QComboBox()
        self.path.addItem('lanelet (live geometry, no extrapolation)', 'lanelet')
        form.addRow('Path source', self.path)
        self.target = QtWidgets.QLineEdit()
        self.target.setPlaceholderText('Optional mapped lanelet ID; required for oncoming/crossing')
        form.addRow('Target lanelet', self.target)
        self.blocker = QtWidgets.QLabel('Shoulder presets disabled: verified occupancy/shoulder screening is unavailable.')
        self.blocker.setWordWrap(True)
        form.addRow(self.blocker)
        self.scenario.currentIndexChanged.connect(self.preset)
        group = QtWidgets.QGroupBox('Scenario configuration — values are reviewed before publication')
        group.setLayout(form)
        layout.addWidget(group)
        buttons = QtWidgets.QHBoxLayout()
        self.start_button = QtWidgets.QPushButton('Start Virtual Emergency Vehicle')
        self.start_button.clicked.connect(self.start)
        self.cancel_button = QtWidgets.QPushButton('Cancel Virtual Emergency Vehicle')
        self.cancel_button.clicked.connect(self.client.cancel)
        clear = QtWidgets.QPushButton('Clear Test Visualization')
        clear.clicked.connect(self.client.clear)
        for button in (self.start_button, self.cancel_button, clear):
            buttons.addWidget(button)
        layout.addLayout(buttons)
        self.message = QtWidgets.QLabel()
        self.message.setWordWrap(True)
        layout.addWidget(self.message)
        self.tabs = QtWidgets.QTabWidget()
        self.views = {}
        for name in ('Live EV / timing', 'Shadow algorithm', 'Production monitor (read only)', 'Status / warnings'):
            view = QtWidgets.QPlainTextEdit()
            view.setReadOnly(True)
            self.views[name] = view
            self.tabs.addTab(view, name)
        layout.addWidget(self.tabs, 1)
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self.refresh)
        self.timer.start(250)
        self.preset()

    def from_mps(self, v):
        self.mph.blockSignals(True)
        self.mph.setValue(v*2.2369362921)
        self.mph.blockSignals(False)

    def from_mph(self, v):
        self.numbers['speed_mps'].blockSignals(True)
        self.numbers['speed_mps'].setValue(v/2.2369362921)
        self.numbers['speed_mps'].blockSignals(False)

    def preset(self):
        values = PRESETS[self.scenario.currentData()]
        for key, value in values.items():
            if key in self.numbers:
                self.numbers[key].setValue(value)
        self.response.setCurrentText(values.get('response_type', 'emergency'))
        self.siren.setChecked(values.get('siren', True))

    def config(self):
        return Config(scenario=self.scenario.currentData(), **{k: v.value() for k, v in self.numbers.items()},
            response_type=self.response.currentText(), siren=self.siren.isChecked(),
            output_format=self.format.currentText(), target_lanelet=self.target.text().strip(),
            station_id=self.client.station, operating_mode=self.operating_mode.currentText()).validate()

    def start(self):
        try:
            c = self.config()
            text = json.dumps(asdict(c), indent=2) + '\n\nPublish only in the isolated shadow domain?'
            if QtWidgets.QMessageBox.question(self, 'Review actual scenario parameters', text) != QtWidgets.QMessageBox.Yes:
                return
            self.client.start(c)
        except Exception as exc:
            self.message.setText(str(exc))

    def refresh(self):
        with self.client.lock:
            s, age = self.client.status, time.monotonic()-self.client.receipt
            connected = age < 2.
            ego = s.get('ego') or {}
            live = s.get('live_monitor') or {}
            op_code = (live.get('operation_mode') or {}).get('mode')
            op = {0:'UNKNOWN', 1:'STOP', 2:'AUTONOMOUS', 3:'LOCAL', 4:'REMOTE'}.get(op_code, 'unavailable')
            sample = s.get('sample') or {}
            algorithm = sample.get('algorithm') or {}
            self.vehicle.setText(f"ROS: {'connected' if connected else 'DISCONNECTED'} | "
                f"profile: {s.get('mode','?')} | live/shadow domains: {s.get('live_domain','?')}/{s.get('shadow_domain','?')} | "
                f"localization: {s.get('localization_fresh',False)} | route: {s.get('active_route',False)} | "
                f"map: {s.get('map_available',False)} | lanelet: {s.get('current_lanelet_id')}\n"
                f"ego x/y: {ego.get('x')}/{ego.get('y')} | yaw: {ego.get('yaw')} rad | "
                f"speed: {ego.get('speed')} m/s | operation mode: {op} | generator: {s.get('generator_available',False)} | "
                f"yield heartbeat fresh: {s.get('emergency_yield_available',False)}")
            shoulder = self.scenario.currentData() in ('behind_shoulder', 'behind_no_shoulder')
            ready = (connected and s.get('isolation_verified') and s.get('localization_fresh')
                     and s.get('active_route') and s.get('map_available') and not shoulder
                     and self.operating_mode.currentText() == s.get('mode')
                     and s.get('mode') in ('shadow', 'simulation-validation')
                     and s.get('evaluator', {}).get('ready', False))
            self.start_button.setEnabled(bool(ready and s.get('state') not in ('STARTING', 'VALIDATING', 'RUNNING', 'CANCELLING')))
            self.message.setText(f"{s.get('state','DISCONNECTED')}: {s.get('reason','')} {self.client.message}\n{s.get('isolation_error','')}\nActive vehicle delivery is disabled pending a separate safety review.")
            ev = {k: v for k, v in sample.items() if k not in ('algorithm', 'ego')}
            ev['algorithm_tau_s'] = [t.get('tau_s') for t in algorithm.get('tracks', []) if 'tau_s' in t]
            ev['timing_note'] = 'Algorithm tau retains its existing definition; relative_catchup_time_s uses relative closing speed.'
            values = [ev, algorithm, live, {k: v for k, v in s.items() if k not in ('sample', 'live_monitor')}]
            for view, value in zip(self.views.values(), values):
                view.setPlainText(json.dumps(value, indent=2))

    def closeEvent(self, event):
        self.timer.stop()
        self.client.close()
        event.accept()


def main(argv=None):
    parser = argparse.ArgumentParser()
    parser.add_argument('--live-domain', type=int, default=0)
    parser.add_argument('--shadow-domain', type=int, default=191)
    parser.add_argument('--station-id', type=lambda value: int(value, 0), default=None)
    args = parser.parse_args(argv)
    P.domains(args.live_domain, args.shadow_domain)
    os.environ['ROS_LOCALHOST_ONLY'] = '1'
    os.environ.pop('CYCLONEDDS_URI', None)
    app = QtWidgets.QApplication([sys.argv[0]])
    client = Client(args.shadow_domain, args.station_id)
    window = Window(client)
    window.show()
    try:
        app.exec_()
    finally:
        if client.context.ok():
            client.close()
