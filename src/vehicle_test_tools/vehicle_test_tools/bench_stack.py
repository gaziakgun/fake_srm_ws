"""BENCH ONLY — NO PHYSICAL VEHICLE. Isolated stop-bridge bench stack (H2 B11 / S3), development machine only.

Three reserved localhost test domains, refused unless all lie in [128,232] (operational domains such as 5
are refused before anything starts), with ROS_LOCALHOST_ONLY=1 and no custom DDS configuration:

  EMULATED VEHICLE domain: the REAL installed autoware_vehicle_cmd_gate (reviewed parameter file with only
      check_external_emergency_heartbeat=false, pacifica vehicle_info, production remaps), the REAL
      autoware_lanelet2_map_loader with bench_world's synthetic road, the simulated plant
      (bench_vehicle_plant.py), the S2 relay's subscribe-only tap and the two BRIDGE-V halves.
  REPLICA domain: the S2 mirror, the two BRIDGE-R halves, the INSTALLED complete coordinator and supervisor
      (stop_bridge_bench_coordinator.launch.py: hil_stop_only with only the two stop services re-pointed).
  SHADOW domain: optionally the existing backend + evaluator, whose bench delivery forwards the synthetic
      ambulance to the coordinator's HIL inputs (stop_bridge_bench_delivery.py), and the panel.

No DBW, vehicle interface, CAN or actuator exists anywhere; the stack refuses to start if the emulated
vehicle domain already holds any node. Processes are stopped only by the PIDs this stack recorded.
"""
import argparse
import json
import os
import re
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path

from . import bench_world as W
from . import stop_bridge as B

LABEL = 'BENCH ONLY — NO PHYSICAL VEHICLE'
HIL_BSM = '/v2x_hil/observations/bsm'
HIL_SRM = '/v2x_hil/observations/srm'
STATION = 'F0000001'
COORDINATOR_SOURCE, WATCHDOG_SOURCE = B.SOURCES['yield'].request_source, B.SOURCES['watchdog'].request_source
HIL_STATE_FILE = '/tmp/cuip_v2x_emergency_yield_hil_supervisor_state.json'
GATE_REMAPS = (('input/mrm_state', '/system/fail_safe/mrm_state'),
               ('input/auto/control_cmd', '/control/trajectory_follower/control_cmd'),
               ('input/emergency/control_cmd', '/system/emergency/control_cmd'), ('input/engage', '/autoware/engage'),
               ('input/kinematics', '/localization/kinematic_state'),
               ('input/operation_mode', '/system/operation_mode/state'), ('input/gate_mode', '/control/gate_mode_cmd'),
               ('output/control_cmd', '/control/command/control_cmd'))


def domains_error(vehicle, replica, shadow):
    try:
        B.bench_domains(vehicle, replica)
        B.bench_domains(vehicle, shadow)
        B.bench_domains(replica, shadow)
    except ValueError as exc:
        return f'{exc}. Nothing was started.'
    return ''


def localhost_env(domain):
    env = {k: v for k, v in os.environ.items() if k not in ('CYCLONEDDS_URI', 'FASTRTPS_DEFAULT_PROFILES_FILE',
                                                            'ROS_DISCOVERY_SERVER')}
    env.update(ROS_DOMAIN_ID=str(domain), ROS_LOCALHOST_ONLY='1')
    return env


def wait(predicate, timeout, what, detail=None):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        try:
            value = predicate()
        except (KeyError, TypeError, AttributeError, IndexError):
            value = None
        if value:
            return value
        time.sleep(.01)
    raise AssertionError('timeout: ' + what + (' | ' + detail() if detail else ''))


def jsonl(path):
    try:
        return [json.loads(line) for line in Path(path).read_text().splitlines() if line.strip()]
    except FileNotFoundError:
        return []


def process_children(root):
    found, frontier = {}, [root]
    while frontier:
        parent = frontier.pop()
        for d in os.listdir('/proc'):
            if not d.isdigit():
                continue
            try:
                ppid = int(open(f'/proc/{d}/stat').read().rsplit(')', 1)[1].split()[1])
                if ppid == parent:
                    found[int(d)] = open(f'/proc/{d}/cmdline').read().replace('\0', ' ')
                    frontier.append(int(d))
            except (OSError, ValueError, IndexError):
                pass
    return found


class Proc:
    """A process started by this stack in its own session; stopped only through its recorded PID/group."""

    def __init__(self, logs, name, cmd, domain, stdin=subprocess.DEVNULL):
        self.name, self.log_path = name, Path(logs) / f'{name}.log'
        self.start_offset = self.log_path.stat().st_size if self.log_path.exists() else 0
        self.log = open(self.log_path, 'ab')
        self.p = subprocess.Popen(cmd, env=localhost_env(domain), stdin=stdin, stdout=self.log,
                                  stderr=subprocess.STDOUT, start_new_session=True)
        self.t_start = time.monotonic()

    @property
    def pid(self):
        return self.p.pid

    def alive(self):
        return self.p.poll() is None

    def text(self):
        return self.log_path.read_bytes()[self.start_offset:].decode(errors='replace')

    def children(self):
        return process_children(self.p.pid)

    def stop(self, timeout=10.):
        if self.alive():
            for pid in [self.p.pid, *self.children()]:
                try:
                    os.kill(pid, signal.SIGCONT)
                except ProcessLookupError:
                    pass
            try:
                os.killpg(self.p.pid, signal.SIGINT)
            except ProcessLookupError:
                pass
            try:
                self.p.wait(timeout=timeout)
            except subprocess.TimeoutExpired:
                os.killpg(self.p.pid, signal.SIGKILL)
                self.p.wait()
        if self.p.stdin:
            try:
                self.p.stdin.close()
            except OSError:
                pass
        self.log.close()


class Bridge(Proc):
    def __init__(self, logs, source, vehicle, replica, arm, tag=''):
        self.source = source
        self.request_log = str(Path(logs) / f'bridge_{source}{tag}.jsonl')
        cmd = ['ros2', 'run', 'vehicle_test_tools', 'vehicle_test_stop_bridge', '--source', source,
               '--vehicle-domain', str(vehicle), '--replica-domain', str(replica), '--log-file', self.request_log,
               '--arm', arm]
        super().__init__(logs, f'bridge_{source}{tag}', cmd, vehicle)
        found = wait(lambda: re.findall(r'BRIDGE-V pid (\d+).*BRIDGE-R pid (\d+)', self.text()) or not self.alive(),
                     30., f'{source} bridge start')
        if found is True or not self.alive():
            raise RuntimeError(self.text()[-2000:])
        self.v_pid, self.r_pid = (int(x) for x in found[-1])

    def r_events(self, event=None):
        return [e for e in jsonl(self.request_log) if event is None or e.get('event') == event]

    def v_events(self, event=None):
        return [e for e in jsonl(self.request_log + '.vehicle.jsonl') if event is None or e.get('event') == event]

    def kill(self, half, sig=signal.SIGKILL):
        os.kill(self.v_pid if half == 'V' else self.r_pid, sig)

    def stop(self, timeout=10.):
        for pid in (self.v_pid, self.r_pid):
            try:
                os.kill(pid, signal.SIGCONT)
            except ProcessLookupError:
                pass
        super().stop(timeout)


class Domain:
    """A test-harness DDS context (read-only observers, BSM source and operator service clients)."""

    def __init__(self, domain):
        from rclpy.context import Context
        from rclpy.executors import MultiThreadedExecutor
        self.ctx = Context()
        self.ctx.init(args=[], domain_id=domain)
        self.executor = MultiThreadedExecutor(context=self.ctx, num_threads=3)
        self.nodes = []
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()

    def node(self, name):
        from rclpy.node import Node
        node = Node(name, context=self.ctx, enable_rosout=False, start_parameter_services=False,
                    use_global_arguments=False)
        self.executor.add_node(node)
        self.nodes.append(node)
        return node

    def close(self):
        self.executor.shutdown(timeout_sec=2.)
        for node in self.nodes:
            node.destroy_node()
        self.ctx.try_shutdown()


def domain_nodes(domain, seconds=2.5):
    d = Domain(domain)
    try:
        probe = d.node('_vehicle_test_bench_probe')
        time.sleep(seconds)
        return sorted(n for n, _ in probe.get_node_names_and_namespaces()
                      if n != '_vehicle_test_bench_probe' and not n.startswith('_ros2cli_daemon_'))
    finally:
        d.close()


class Stack:
    """Starts and observes the bench. ``bsm_source``: this harness publishes the synthetic ambulance BSM on
    the HIL input (B11); otherwise the backend's bench delivery does (GUI)."""

    def __init__(self, logs, vehicle=140, replica=141, shadow=142, cruise=8., tau=.2, bsm_source=True,
                 arm='bench-b11:bench-only'):
        error = domains_error(vehicle, replica, shadow) or B.bench_environment_error(os.environ)
        if error:
            raise SystemExit(error)
        self.logs = Path(logs)
        self.logs.mkdir(parents=True, exist_ok=True)
        self.vehicle, self.replica, self.shadow = vehicle, replica, shadow
        self.cruise, self.tau, self.bsm_source, self.arm = cruise, tau, bsm_source, arm
        self.gate = self.loader = self.plant = self.relay = self.launch = self.backend = self.evaluator = None
        self.bridges, self.count = {}, 0
        self.lock = threading.RLock()
        self.timeline = []                   # (mono, wall, kind, value) of observed changes
        self.latest = {}
        self.gate_hist, self.out_log = [], []
        self.amb = None
        self.bsm_on = True
        self.bsm_count = 0
        self.vdom = self.rdom = None

    # ------------------------------------------------------------------ observers
    def open_vehicle_observer(self):
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        from std_msgs.msg import String
        from tier4_control_msgs.msg import IsStopped
        from autoware_control_msgs.msg import Control
        from .bench_vehicle_plant import STATUS_TOPIC
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.vdom = Domain(self.vehicle)
        self.vobs = self.vdom.node('vehicle_test_bench_vehicle_observer')
        self.vobs.create_subscription(IsStopped, '/control/vehicle_cmd_gate/is_stopped', self.on_gate, latched)
        self.vobs.create_subscription(Control, '/control/command/control_cmd', self.on_out, latched)
        self.vobs.create_subscription(String, STATUS_TOPIC, lambda m: self.on_json('plant', m), 10)

    def open_replica_observer(self):
        """Only after the relay started: its startup probe refuses an occupied replica domain."""
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        from std_msgs.msg import String
        from std_srvs.srv import Trigger
        from tier4_control_msgs.msg import IsStopped
        from . import vehicle_shadow as V
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.rdom = Domain(self.replica)
        self.robs = self.rdom.node('vehicle_test_bench_replica_observer')
        topics = {'relay': V.RELAY_STATUS, 'coordinator': '/v2x/emergency_yield/status',
                  'supervisor': '/v2x/emergency_yield/supervisor/status',
                  'bridge_yield': B.status_topic('yield'), 'bridge_watchdog': B.status_topic('watchdog')}
        for key, topic in topics.items():
            self.robs.create_subscription(String, topic, lambda m, key=key: self.on_json(key, m), latched)
        self.robs.create_subscription(IsStopped, '/control/vehicle_cmd_gate/is_stopped',
                                      lambda m: self.note('replica_is_stopped', list(m.requested_sources)), latched)
        self.trigger_clients = {name: self.robs.create_client(Trigger, name) for name in (
            '/v2x/emergency_yield/confirm_resume', '/v2x/emergency_yield/prepare_reset',
            '/emergency_yield_supervisor/reset')}
        if self.bsm_source:
            from rclpy.qos import QoSProfile as Q
            self.bsm_pub = self.robs.create_publisher(String, HIL_BSM, Q(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
            self.robs.create_timer(.1, self.publish_bsm)
            self.robs.create_timer(.02, self.move_ambulance)

    def note(self, kind, value):
        now = time.monotonic()
        with self.lock:
            last = self.latest.get('note:' + kind)
            if last != value:
                self.latest['note:' + kind] = value
                self.timeline.append((now, time.time(), kind, value))

    def on_json(self, key, msg):
        data = json.loads(msg.data)
        now = time.monotonic()
        with self.lock:
            self.latest[key] = (data, now)
        if key == 'coordinator':
            ack = data.get('stop_acknowledgment') or {}
            self.note('coordinator_state', data.get('state'))
            self.note('coordinator_action', (data.get('recommended_action'), data.get('executed_action')))
            self.note('coordinator_ownership', ack.get('ownership_state'))
            self.note('coordinator_faults', sorted(f.get('name') if isinstance(f, dict) else str(f)
                                                   for f in (data.get('faults') or [])))
        elif key == 'supervisor':
            self.note('supervisor', (data.get('node_state'), data.get('alarm'), data.get('stop_held_in_gate'),
                                     data.get('latch_reason')))
        elif key.startswith('bridge_'):
            self.note(key, (data.get('state'), data.get('latched_fault')))
        elif key == 'relay':
            self.note('relay', (data.get('ok'), data.get('gate_trusted')))

    def on_gate(self, msg):
        now = time.monotonic()
        with self.lock:
            self.gate_hist.append((now, time.time(), list(msg.requested_sources)))
        self.note('gate_sources', list(msg.requested_sources))

    def on_out(self, msg):
        with self.lock:
            self.out_log.append((time.monotonic(), msg.longitudinal.velocity, msg.longitudinal.acceleration))
            del self.out_log[:-6000]

    def status(self, key, max_age=1.5):
        with self.lock:
            value = self.latest.get(key)
        return value[0] if value and time.monotonic() - value[1] <= max_age else None

    def coordinator(self):
        return self.status('coordinator') or {}

    def supervisor(self):
        return self.status('supervisor') or {}

    def plant_status(self):
        return self.status('plant', .5) or {}

    def ack(self):
        return self.coordinator().get('stop_acknowledgment') or {}

    def faults(self):
        return [f.get('name') if isinstance(f, dict) else str(f) for f in (self.coordinator().get('faults') or [])]

    def sup_faults(self):
        return [f['name'] for f in (self.supervisor().get('stop_acknowledgment') or {}).get('faults', [])]

    def sources(self):
        with self.lock:
            return list(self.gate_hist[-1][2]) if self.gate_hist else None

    def output(self):
        with self.lock:
            return self.out_log[-1] if self.out_log else None

    def speed(self):
        return self.plant_status().get('speed')

    def ego_x(self):
        return self.plant_status().get('x')

    def bridge_state(self, key):
        return (self.status('bridge_' + key) or {}).get('state')

    def describe(self):
        c, s = self.coordinator(), self.supervisor()
        return (f'state={c.get("state")} reason={c.get("reason")!r} faults={self.faults()} '
                f'ownership={self.ack().get("ownership_state")} sources={self.sources()} speed={self.speed()} '
                f'gap={self.gap():.1f} sup={(s.get("node_state"), s.get("alarm"), s.get("latch_reason"))} '
                f'bridges={self.bridge_state("yield")}/{self.bridge_state("watchdog")}')

    # ------------------------------------------------------------------ synthetic ambulance (B11 only)
    def set_amb(self, gap, v, y=W.LANE_WIDTH):
        x = self.ego_x()
        if x is None:
            raise RuntimeError('no fresh plant status: cannot place the synthetic ambulance')
        with self.lock:
            self.amb = dict(x=x + gap, y=y, v=v, t=time.monotonic())

    def set_amb_speed(self, v):
        with self.lock:
            if self.amb:
                self.amb['v'] = v

    def clear_amb(self):
        with self.lock:
            self.amb = None

    def move_ambulance(self):
        now = time.monotonic()
        with self.lock:
            if self.amb:
                self.amb['x'] += self.amb['v'] * (now - self.amb['t'])
                self.amb['t'] = now

    def gap(self):
        with self.lock:
            amb = dict(self.amb) if self.amb else None
        x = self.ego_x()
        return amb['x'] - x if amb and x is not None else float('nan')

    def publish_bsm(self):
        from std_msgs.msg import String
        with self.lock:
            amb = dict(self.amb) if self.amb else None
            on = self.bsm_on
        if amb is None or not on:
            return
        lat, lon = W.projection().inverse(amb['x'], amb['y'])
        utc = time.time()
        self.bsm_count = (self.bsm_count + 1) % 128
        core = dict(msgCnt=self.bsm_count, id=STATION, secMark=int((utc % 60.) * 1000.) % 60000,
                    lat=int(round(lat * 1e7)), long=int(round(lon * 1e7)), elev=0,
                    speed=int(round(amb['v'] / .02)), heading=7200)
        va = dict(sspRights=0, sirenUse='inUse', lightsUse='inUse', multi='unavailable', responseType='emergency')
        body = {'coreData': core, 'partII': [{'partII-Id': 1, 'partII-Value':
                                              ['SpecialVehicleExtensions', {'vehicleAlerts': va}]}]}
        self.bsm_pub.publish(String(data=json.dumps({'messageId': 20, 'value': ['BasicSafetyMessage', body]})))
        self.note('ambulance', 'publishing')

    # ------------------------------------------------------------------ operator actions (replica domain)
    def trigger(self, name, timeout=6.):
        from std_srvs.srv import Trigger
        client = self.trigger_clients[name]
        if not client.wait_for_service(timeout_sec=5.):
            return None, 'service unavailable'
        future = client.call_async(Trigger.Request())
        wait(future.done, timeout, name + ' response')
        result = future.result()
        self.note('operator', (name, result.success, result.message[:120]))
        return result.success, result.message

    def confirm(self):
        return self.trigger('/v2x/emergency_yield/confirm_resume')

    def plant_command(self, **command):
        self.plant.p.stdin.write((json.dumps(command) + '\n').encode())
        self.plant.p.stdin.flush()
        self.note('plant_command', command)

    def bench_r1(self):
        """R1 in the bridged layout (D-m): prepare_reset and the supervisor reset in the REPLICA domain, then the
        installed reset_stop tool in the emulated VEHICLE domain, where the gate's own set_stop exists. There it
        finds no coordinator or supervisor, so it releases leftover sources directly (bench operator action,
        outside the bridges)."""
        steps = {}
        end = time.monotonic() + 10.
        while True:
            ok, msg = self.trigger('/v2x/emergency_yield/prepare_reset')
            if ok or time.monotonic() > end:
                break
            time.sleep(.3)
        steps['prepare_reset'] = (ok, msg)
        steps['supervisor_reset'] = self.trigger('/emergency_yield_supervisor/reset')
        p = subprocess.run(['ros2', 'run', 'cuip_v2x_emergency_yield', 'reset_stop', '--confirm-scene-clear'],
                           env=localhost_env(self.vehicle), capture_output=True, text=True, timeout=90)
        lines = [ln for ln in p.stdout.splitlines() if ln.startswith('{')]
        steps['reset_stop_vehicle_domain'] = dict(returncode=p.returncode,
                                                  result=json.loads(lines[-1]) if lines else None,
                                                  stderr=p.stderr[-300:])
        self.note('operator', ('bench_r1', steps['reset_stop_vehicle_domain']['returncode']))
        return steps

    def clean_gate(self, timeout=5.):
        """Harness-only reset between scenarios: release every leftover source directly on the gate. Refused
        while a bridge or the coordinator launch runs; the temporary client exists only for these calls."""
        from tier4_control_msgs.srv import SetStop
        if self.bridges or (self.launch and self.launch.alive()):
            raise RuntimeError('clean_gate: stop the bridges and the coordinator launch first')
        leftover = list(self.sources() or [])
        if not leftover:
            return []
        client = self.vobs.create_client(SetStop, '/control/vehicle_cmd_gate/set_stop')
        try:
            if not client.wait_for_service(timeout_sec=5.):
                raise RuntimeError('clean_gate: gate set_stop unavailable')
            for source in leftover:
                future = client.call_async(SetStop.Request(stop=False, request_source=source))
                wait(future.done, timeout, 'clean_gate answer')
        finally:
            self.vobs.destroy_client(client)
        wait(lambda: self.sources() == [], timeout, 'clean gate', self.describe)
        self.note('harness', ('clean_gate', leftover))
        return leftover

    # ------------------------------------------------------------------ components
    def gate_command(self):
        from ament_index_python.packages import get_package_prefix, get_package_share_directory
        prefix = get_package_prefix('autoware_vehicle_cmd_gate')
        share = get_package_share_directory('autoware_vehicle_cmd_gate')
        vehicle = get_package_share_directory('pacifica_vehicle_description')
        params = self.logs / 'gate.param.yaml'
        text = open(os.path.join(share, 'config', 'vehicle_cmd_gate.param.yaml')).read()
        params.write_text(text.replace('$(var check_external_emergency_heartbeat)', 'false'))
        cmd = [os.path.join(prefix, 'lib', 'autoware_vehicle_cmd_gate', 'vehicle_cmd_gate_exe'), '--ros-args',
               '-r', '__node:=vehicle_cmd_gate', '-r', '__ns:=/control', '--params-file', str(params),
               '--params-file', os.path.join(vehicle, 'config', 'vehicle_info.param.yaml')]
        for a, b in GATE_REMAPS:
            cmd += ['-r', f'{a}:={b}']
        return cmd

    def start_gate(self):
        self.gate = Proc(self.logs, 'gate', self.gate_command(), self.vehicle)
        return self.gate

    def stop_gate(self):
        if self.gate:
            self.gate.stop()

    def start_relay(self):
        self.relay = Proc(self.logs, 'relay', ['ros2', 'run', 'vehicle_test_tools', 'vehicle_test_context_relay',
                                               '--vehicle-domain', str(self.vehicle), '--replica-domain',
                                               str(self.replica), '--shadow-domain', str(self.shadow)], self.vehicle)
        wait(lambda: 'mirror pid' in self.relay.text() or not self.relay.alive(), 45., 'relay start')
        if not self.relay.alive():
            raise RuntimeError(self.relay.text()[-2000:])

    def start_launch(self):
        self.launch = Proc(self.logs, 'coordinator_launch', [
            'ros2', 'launch', 'vehicle_test_tools', 'stop_bridge_bench_coordinator.launch.py',
            f'vehicle_domain:={self.vehicle}', f'replica_domain:={self.replica}', 'vehicle_model:=pacifica',
            f'log_dir:={self.logs}'], self.replica)

    def stop_launch(self):
        if self.launch:
            kids = self.launch.children()
            self.launch.stop()
            for pid in kids:                      # children of this launch only (respawned ones included)
                try:
                    os.kill(pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass

    def launch_pid(self, exe):
        for pid, cmd in self.launch.children().items():
            if f'lib/cuip_v2x_emergency_yield/{exe} ' in cmd + ' ' and 'ros2 launch' not in cmd:
                return pid
        return None

    def start_bridge(self, source):
        self.count += 1
        bridge = Bridge(self.logs, source, self.vehicle, self.replica, self.arm, tag=f'_{self.count:03d}')
        self.bridges[source] = bridge
        return bridge

    def bench_parameters(self):
        return self.logs / 'stop_bridge_bench_hil_stop_only.yaml'

    def start_backend(self, station=0xf0000001):
        params = str(self.bench_parameters())
        common = ['--mode', 'simulation-validation', '--live-domain', str(self.replica),
                  '--shadow-domain', str(self.shadow), '--params-file', params]
        self.evaluator = Proc(self.logs, 'evaluator', ['ros2', 'run', 'vehicle_test_tools', 'vehicle_test_evaluator',
                                                       *common], self.shadow)
        self.backend = Proc(self.logs, 'backend', [
            'ros2', 'run', 'vehicle_test_tools', 'vehicle_test_backend', *common, '--stop-bridge-bench-delivery',
            '--vehicle-domain', str(self.vehicle), '--station-id', hex(station), '--log-root',
            str(self.logs / 'generator_runs')], self.shadow)

    def start(self, backend=False, bridges=True):
        """Bring the stack up in dependency order; returns startup timings."""
        t0 = time.monotonic()
        others = [cmd for cmd in self.hil_processes()]
        if others:
            raise RuntimeError(f'another hil_stop_only/bench coordinator is running (shared HIL state file): {others}')
        for domain in (self.vehicle, self.replica, self.shadow):
            nodes = domain_nodes(domain)
            if nodes:
                raise RuntimeError(f'bench domain {domain} is not empty: {nodes}. Nothing was started.')
        if os.path.exists(HIL_STATE_FILE):
            os.remove(HIL_STATE_FILE)
        osm = W.write_osm(self.logs)
        self.loader = Proc(self.logs, 'map_loader', W.map_loader_command(osm), self.vehicle)
        self.plant = Proc(self.logs, 'plant', ['ros2', 'run', 'vehicle_test_tools', 'vehicle_test_bench_plant',
                                               '--vehicle-domain', str(self.vehicle), '--cruise', str(self.cruise),
                                               '--tau', str(self.tau), '--log-file', str(self.logs / 'plant.jsonl')],
                          self.vehicle, stdin=subprocess.PIPE)
        self.open_vehicle_observer()
        self.start_gate()
        wait(lambda: self.output() is not None and self.sources() is not None and self.plant_status(), 30.,
             'gate output, gate state and plant status')
        timings = dict(gate_s=round(time.monotonic() - t0, 2))
        self.start_relay()
        self.open_replica_observer()
        timings['relay_s'] = round(time.monotonic() - t0, 2)
        self.start_launch()
        wait(lambda: self.coordinator() and self.supervisor().get('node_state') == 'alive', 60.,
             'coordinator status and supervisor alive', self.describe)
        timings['coordinator_s'] = round(time.monotonic() - t0, 2)
        if bridges:
            self.start_bridges()
            timings['bridges_armed_s'] = round(time.monotonic() - t0, 2)
        if backend:
            self.start_backend()
        return timings

    def start_bridges(self):
        for source in ('yield', 'watchdog'):
            self.start_bridge(source)
        wait(lambda: self.bridge_state('yield') == 'ARMED' and self.bridge_state('watchdog') == 'ARMED', 30.,
             'both bridges ARMED', lambda: json.dumps({k: (self.status('bridge_' + k) or {}).get('arm_conditions')
                                                       for k in ('yield', 'watchdog')})[:1500])

    def stop_bridges(self):
        for bridge in list(self.bridges.values()):
            bridge.stop()
        self.bridges = {}

    def hil_processes(self):
        found = []
        for d in os.listdir('/proc'):
            if d.isdigit() and int(d) != os.getpid():
                try:
                    cmd = open(f'/proc/{d}/cmdline').read().replace('\0', ' ')
                except OSError:
                    continue
                if 'hil_stop_only' in cmd or 'stop_bridge_bench_coordinator' in cmd:
                    found.append(cmd[:160])
        return found

    def stop(self):
        for proc in (self.backend, self.evaluator):
            if proc:
                proc.stop()
        self.stop_launch()
        self.stop_bridges()
        for proc in (self.relay, self.gate, self.plant, self.loader):
            if proc:
                proc.stop()
        for d in (self.rdom, self.vdom):
            if d:
                d.close()
        if os.path.exists(HIL_STATE_FILE):
            os.remove(HIL_STATE_FILE)

    def pids(self):
        out = {name: getattr(self, name).pid for name in ('loader', 'plant', 'gate', 'relay', 'launch', 'backend',
                                                          'evaluator') if getattr(self, name)}
        for key, bridge in self.bridges.items():
            out[f'bridge_{key}'] = dict(supervisor=bridge.pid, V=bridge.v_pid, R=bridge.r_pid)
        return out


def arguments(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--vehicle-domain', type=int, default=143)
    parser.add_argument('--replica-domain', type=int, default=144)
    parser.add_argument('--shadow-domain', type=int, default=145)
    parser.add_argument('--log-dir', required=True)
    parser.add_argument('--cruise', type=float, default=8.)
    parser.add_argument('--arm', default='bench-gui:bench-only', help='<run-id>:<approval-ref> for both bridges')
    parser.add_argument('--no-backend', action='store_true', help='do not start the backend and evaluator')
    return parser.parse_args(argv)


def main(argv=None):
    o = arguments(argv)
    os.environ['ROS_LOCALHOST_ONLY'] = '1'
    for key in ('CYCLONEDDS_URI', 'FASTRTPS_DEFAULT_PROFILES_FILE', 'ROS_DISCOVERY_SERVER'):
        os.environ.pop(key, None)
    error = domains_error(o.vehicle_domain, o.replica_domain, o.shadow_domain)
    if error:
        raise SystemExit(error)
    stack = Stack(o.log_dir, o.vehicle_domain, o.replica_domain, o.shadow_domain, o.cruise, bsm_source=False,
                  arm=o.arm)
    stopped = threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stopped.set())
    try:
        timings = stack.start(backend=not o.no_backend)
        print(f'[bench stack] {LABEL}: vehicle {o.vehicle_domain} / replica {o.replica_domain} / shadow '
              f'{o.shadow_domain}; up {timings}; pids {json.dumps(stack.pids())}', flush=True)
        print(f'[bench stack] panel: ros2 run vehicle_test_tools vehicle_test_panel --live-domain {o.replica_domain} '
              f'--shadow-domain {o.shadow_domain} --station-id 0xf0000001 --bench-vehicle-domain {o.vehicle_domain}',
              flush=True)
        while not stopped.wait(.5):
            dead = [p.name for p in (stack.gate, stack.plant, stack.relay, stack.launch, stack.loader) if not p.alive()]
            if dead:
                print(f'[bench stack] component exited: {dead}; stopping the bench', flush=True)
                break
    finally:
        stack.stop()
        print('[bench stack] stopped every process this stack started', flush=True)
    sys.exit(0)
