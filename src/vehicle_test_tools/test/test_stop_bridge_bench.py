"""H2 S1 per-source stop bridge: isolated BENCH tests with the real installed Autoware vehicle_cmd_gate.

Opt-in: STOP_BRIDGE_BENCH=1 (about 10 min; STOP_BRIDGE_B10=1 adds the 1000-request latency series, about
5 min more). Evidence JSON: STOP_BRIDGE_REPORT=<path>. Logs: STOP_BRIDGE_LOGS=<dir> (default tmp_path).

  EMULATED VEHICLE domain 176 (localhost): the INSTALLED autoware_vehicle_cmd_gate (its reviewed
      parameter file with only check_external_emergency_heartbeat=false, pacifica vehicle_info, production
      remaps), the S2 relay's subscribe-only tap, the two BRIDGE-V halves and a read-only test observer
      (plus, only in the tests that need them, a duplicate set_stop server or is_stopped publisher).
  REPLICA domain 177 (localhost): the S2 mirror, the two BRIDGE-R halves, the INSTALLED unchanged
      yield_supervisor 7bccd21 (hil_stop_only, execute_actions true, watchdog.stop_service pointed at its
      bridge), the coordinator writer double (test/stop_bridge_writer_double.py: the installed
      AutowareAdapter + ActionAuthority('hil_stop_only', True), node emergency_yield) and a test observer.
  SHADOW domain 178: must merely be empty (the relay probes it).

No vehicle interface, DBW, actuator, Autoware MRM graph or network interface other than loopback. No
SRM/BSM at all. Never domain 5: the bridge itself refuses any vehicle domain outside [128,232].
"""
import json
import os
import re
import signal
import statistics
import subprocess
import threading
import time
from pathlib import Path

import pytest

if os.environ.get('STOP_BRIDGE_BENCH') != '1':
    pytest.skip('stop-bridge bench is opt-in: STOP_BRIDGE_BENCH=1', allow_module_level=True)
if os.environ.get('ROS_LOCALHOST_ONLY') != '1' or os.environ.get('CYCLONEDDS_URI'):
    pytest.skip('stop-bridge bench needs ROS_LOCALHOST_ONLY=1 and no CYCLONEDDS_URI', allow_module_level=True)

from rclpy.context import Context  # noqa: E402
from rclpy.executors import MultiThreadedExecutor  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy  # noqa: E402
from std_msgs.msg import String  # noqa: E402
from std_srvs.srv import Trigger  # noqa: E402
from tier4_control_msgs.msg import IsStopped  # noqa: E402
from tier4_control_msgs.srv import SetStop  # noqa: E402

from vehicle_test_tools import stop_bridge as B  # noqa: E402
from vehicle_test_tools import vehicle_shadow as V  # noqa: E402

VEH, REP, SHD = 176, 177, 178
YIELD, WATCHDOG = B.SOURCES['yield'].request_source, B.SOURCES['watchdog'].request_source
LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
DOUBLE = str(Path(__file__).resolve().parent / 'stop_bridge_writer_double.py')
REPORT = {}
IMPOSTOR = 4242                     # stamp.sec of the duplicate is_stopped publisher's samples (B5)


def localhost_env(domain):
    env = {k: v for k, v in os.environ.items() if k != 'CYCLONEDDS_URI'}
    env.update(ROS_DOMAIN_ID=str(domain), ROS_LOCALHOST_ONLY='1')
    return env


def wait(predicate, timeout, what):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        value = predicate()
        if value:
            return value
        time.sleep(.01)
    raise AssertionError('timeout: ' + what)


def hold(predicate, seconds, what):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        assert predicate(), what
        time.sleep(.02)


def jsonl(path):
    try:
        return [json.loads(line) for line in Path(path).read_text().splitlines() if line.strip()]
    except FileNotFoundError:
        return []


def record(key, **values):
    REPORT.setdefault(key, []).append(values)


def gate_share():
    from ament_index_python.packages import get_package_prefix, get_package_share_directory
    return (get_package_prefix('autoware_vehicle_cmd_gate'), get_package_share_directory('autoware_vehicle_cmd_gate'),
            get_package_share_directory('pacifica_vehicle_description'))


class Domain:
    def __init__(self, domain):
        self.ctx = Context()
        self.ctx.init(args=[], domain_id=domain)
        self.executor = MultiThreadedExecutor(context=self.ctx)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.nodes = []
        self.thread.start()

    def node(self, name, namespace=''):
        node = Node(name, namespace=namespace, context=self.ctx, enable_rosout=False, start_parameter_services=False)
        self.executor.add_node(node)
        self.nodes.append(node)
        return node

    def remove(self, node):
        self.executor.remove_node(node)
        self.nodes.remove(node)
        node.destroy_node()

    def close(self):
        self.executor.shutdown(timeout_sec=2.)
        for node in list(self.nodes):
            node.destroy_node()
        self.ctx.try_shutdown()


class Proc:
    def __init__(self, logs, name, cmd, domain, stdin=subprocess.DEVNULL):
        self.name, self.log_path = name, Path(logs) / f'{name}.log'
        self.start_offset = self.log_path.stat().st_size if self.log_path.exists() else 0
        self.log = open(self.log_path, 'ab')
        self.p = subprocess.Popen(cmd, env=localhost_env(domain), stdin=stdin, stdout=self.log,
                                  stderr=subprocess.STDOUT, start_new_session=True)

    @property
    def pid(self):
        return self.p.pid

    def alive(self):
        return self.p.poll() is None

    def text(self):
        return self.log_path.read_bytes()[self.start_offset:].decode(errors='replace')

    def stop(self, timeout=10.):
        if self.alive():
            for sig in (signal.SIGCONT, signal.SIGINT):
                try:
                    os.killpg(self.p.pid, sig)
                except ProcessLookupError:
                    pass
            try:
                self.p.wait(timeout=timeout)
            except subprocess.TimeoutExpired:
                os.killpg(self.p.pid, signal.SIGKILL)
                self.p.wait()
        self.log.close()


class Bridge(Proc):
    def __init__(self, logs, source, arm='bench-run:bench-only', tag=''):
        self.source = source
        self.request_log = str(Path(logs) / f'bridge_{source}{tag}.jsonl')
        cmd = ['ros2', 'run', 'vehicle_test_tools', 'vehicle_test_stop_bridge', '--source', source,
               '--vehicle-domain', str(VEH), '--replica-domain', str(REP), '--log-file', self.request_log]
        if arm is not None:
            cmd += ['--arm', arm]
        self.t_start = time.time()
        super().__init__(logs, f'bridge_{source}{tag}', cmd, VEH)
        found = wait(lambda: re.findall(r'BRIDGE-V pid (\d+).*BRIDGE-R pid (\d+)', self.text()) or not self.alive(),
                     30., f'{source} bridge start')
        assert found is not True and self.alive(), self.text()
        self.v_pid, self.r_pid = (int(x) for x in found[-1])

    def r_events(self, event=None):
        return [e for e in jsonl(self.request_log) if event is None or e.get('event') == event]

    def v_events(self, event=None):
        return [e for e in jsonl(self.request_log + '.vehicle.jsonl') if event is None or e.get('event') == event]

    def gate_calls(self, since=0.):
        return [e for e in self.v_events('gate_call') if e['t'] >= since]

    def disarmed_at(self):
        events = self.r_events('disarmed')
        return events[0]['t'] if events else None

    def fault(self):
        events = self.r_events('disarmed')
        return events[0]['fault'] if events else None

    def kill(self, half, sig=signal.SIGKILL):
        os.kill(self.v_pid if half == 'V' else self.r_pid, sig)

    def stop(self, timeout=10.):
        for pid in (self.v_pid, self.r_pid):
            try:
                os.kill(pid, signal.SIGCONT)
            except (ProcessLookupError, AttributeError):
                pass
        super().stop(timeout)


class Double(Proc):
    def __init__(self, logs):
        super().__init__(logs, 'writer_double', ['python3', DOUBLE, '--service', B.replica_service('yield')], REP,
                         stdin=subprocess.PIPE)
        wait(lambda: 'writer double ready' in self.text() or not self.alive(), 20., 'writer double start')

    def send(self, **command):
        self.p.stdin.write((json.dumps(command) + '\n').encode())
        self.p.stdin.flush()

    def stop(self, timeout=10.):
        try:
            self.p.stdin.close()
        except OSError:
            pass
        super().stop(timeout)


class Rig:
    def __init__(self, logs):
        self.logs = Path(logs)
        self.logs.mkdir(parents=True, exist_ok=True)
        prefix, share, vehicle = gate_share()
        params = open(os.path.join(share, 'config', 'vehicle_cmd_gate.param.yaml')).read()
        self.gate_params = self.logs / 'gate.param.yaml'
        self.gate_params.write_text(params.replace('$(var check_external_emergency_heartbeat)', 'false'))
        self.gate_cmd = [os.path.join(prefix, 'lib', 'autoware_vehicle_cmd_gate', 'vehicle_cmd_gate_exe'), '--ros-args',
                         '-r', '__node:=vehicle_cmd_gate', '-r', '__ns:=/control', '--params-file', str(self.gate_params),
                         '--params-file', os.path.join(vehicle, 'config', 'vehicle_info.param.yaml')]
        for a, b in (('input/mrm_state', '/system/fail_safe/mrm_state'),
                     ('input/auto/control_cmd', '/control/trajectory_follower/control_cmd'),
                     ('input/emergency/control_cmd', '/system/emergency/control_cmd'), ('input/engage', '/autoware/engage'),
                     ('input/kinematics', '/localization/kinematic_state'),
                     ('input/operation_mode', '/system/operation_mode/state'), ('input/gate_mode', '/control/gate_mode_cmd'),
                     ('output/control_cmd', '/control/command/control_cmd')):
            self.gate_cmd += ['-r', f'{a}:={b}']
        self.gate = self.relay = self.supervisor = self.double = None
        self.bridges = {}
        self.count = 0
        self.vehicle = Domain(VEH)
        self.vobs = self.vehicle.node('bench_vehicle_observer')
        self.gate_hist = []
        self.vobs.create_subscription(IsStopped, '/control/vehicle_cmd_gate/is_stopped', self.on_gate, LATCHED)
        self.replica = None
        self.open_replica()

    # ---------------------------------------------------------------- observers
    def on_gate(self, msg):
        if msg.stamp.sec != IMPOSTOR:        # only the real gate's state (the B5 impostor is marked)
            self.gate_hist.append((time.time(), list(msg.requested_sources)))

    def open_replica(self):
        self.replica = Domain(REP)
        self.robs = self.replica.node('bench_replica_observer')
        self.latest = {}
        topics = {'relay': V.RELAY_STATUS, 'double': '/v2x/emergency_yield/status',
                  'supervisor': '/v2x/emergency_yield/supervisor/status',
                  'bridge_yield': B.status_topic('yield'), 'bridge_watchdog': B.status_topic('watchdog')}
        for key, topic in topics.items():
            self.robs.create_subscription(String, topic, lambda m, key=key: self.latest.__setitem__(
                key, (json.loads(m.data), time.monotonic())), LATCHED)
        self.reset_client = self.robs.create_client(Trigger, '/emergency_yield_supervisor/reset')

    def close_replica(self):
        self.replica.close()
        self.replica = None

    def status(self, key, max_age=1.5):
        value = self.latest.get(key)
        return value[0] if value and time.monotonic() - value[1] <= max_age else None

    def sources(self):
        return self.gate_hist[-1][1] if self.gate_hist else []

    def gate_changes_since(self, t):
        return [h for h in self.gate_hist if h[0] >= t]

    def bridge_state(self, source):
        return (self.status(f'bridge_{source}') or {}).get('state')

    def double_status(self):
        return self.status('double') or {}

    def sup(self):
        return self.status('supervisor') or {}

    def sup_faults(self):
        return [f['name'] for f in (self.sup().get('stop_acknowledgment') or {}).get('faults', [])]

    def reset_supervisor(self):
        assert self.reset_client.wait_for_service(5.)
        future = self.reset_client.call_async(Trigger.Request())
        wait(future.done, 5., 'supervisor reset answer')
        return future.result()

    def vehicle_nodes(self):
        return sorted(n for n, _ in self.vobs.get_node_names_and_namespaces())

    def replica_nodes(self):
        return sorted(n for n, _ in self.robs.get_node_names_and_namespaces())

    # ---------------------------------------------------------------- components
    def start_gate(self):
        self.gate = Proc(self.logs, 'gate', self.gate_cmd, VEH)

    def start_relay(self):
        self.relay = Proc(self.logs, 'relay', ['ros2', 'run', 'vehicle_test_tools', 'vehicle_test_context_relay',
                                               '--vehicle-domain', str(VEH), '--replica-domain', str(REP),
                                               '--shadow-domain', str(SHD)], VEH)
        wait(lambda: 'mirror pid' in self.relay.text() or not self.relay.alive(), 45., 'relay start')
        assert self.relay.alive(), self.relay.text()

    def start_supervisor(self, *extra):
        self.supervisor = Proc(self.logs, 'supervisor', [
            'ros2', 'run', 'cuip_v2x_emergency_yield', 'yield_supervisor', '--ros-args', '-p', 'execute_actions:=true',
            '-p', 'deployment_profile:=hil_stop_only', '-p', f'watchdog.stop_service:={B.replica_service("watchdog")}',
            *extra], REP)

    def start_bridge(self, source, **kw):
        self.count += 1
        bridge = Bridge(self.logs, source, tag=f'_{self.count:03d}', **kw)
        self.bridges[source] = bridge
        return bridge

    def stop_all(self, gate=True):
        for bridge in list(self.bridges.values()):
            bridge.stop()
        self.bridges = {}
        for proc in (self.double, self.supervisor):
            if proc is not None:
                proc.stop()
        self.double = self.supervisor = None
        if gate and self.gate is not None:
            self.gate.stop()
            self.gate = None

    def fresh(self, bridges=('yield', 'watchdog'), arm='bench-run:bench-only', supervisor=(), double=True,
              gate=True):
        """Stop the bridges, writers and gate; restart them (relay too if it is down); arm the bridges."""
        self.stop_all()
        wait(lambda: not any(n == 'vehicle_cmd_gate' or n.startswith('_vehicle_test_stop_bridge_')
                             for n in self.vehicle_nodes()), 30., 'vehicle domain clear of gate and bridges')
        wait(lambda: not any(n in ('emergency_yield', 'emergency_yield_supervisor') or n.startswith('vehicle_test_stop_bridge')
                             for n in self.replica_nodes()), 30., 'replica domain clear of writers and bridges')
        if self.relay is None or not self.relay.alive():
            if self.relay is not None:
                self.relay.stop()
            self.close_replica()
            self.start_relay()
            self.open_replica()
        before = (self.status('relay', 5.) or {}).get('gate_trust', {}).get('vehicle_gid')
        self.gate_hist.clear()
        if gate:
            self.start_gate()
            wait(lambda: (self.status('relay') or {}).get('gate_trusted') is True
                 and self.status('relay')['gate_trust'].get('vehicle_gid') not in (None, before), 30.,
                 'relay trusts the new gate')
        self.start_supervisor(*supervisor)
        if double:
            self.double = Double(self.logs)
        wait(lambda: self.sup() and (not double or self.double_status()), 30., 'writer statuses')
        for source in bridges:
            self.start_bridge(source, arm=arm)
        if arm is not None:
            for source in bridges:
                wait(lambda s=source: self.bridge_state(s) == 'ARMED', 20., f'{source} bridge ARMED')

    def close(self):
        self.stop_all()
        if self.relay is not None:
            self.relay.stop()
        if self.replica is not None:
            self.replica.close()
        self.vehicle.close()

    # ---------------------------------------------------------------- stop actions
    def coordinator_stop(self):
        t = time.time()
        self.double.send(cmd='want', stop=True)
        wait(lambda: self.double_status().get('hold_confirmed'), 5., 'coordinator stop confirmed')
        ack = self.double_status()['stop_acknowledgment']
        return dict(t=t, response_s=ack['response_latency_s'], ownership_s=ack['ownership_latency_s'])

    def watchdog_stop(self):
        self.double.send(cmd='mode', mode='stopping')
        time.sleep(.3)
        t = time.time()
        self.double.send(cmd='heartbeat', on=False)
        wait(lambda: self.sup().get('stop_held_in_gate') is True, 5., 'watchdog stop held')
        ack = self.sup()['stop_acknowledgment']
        return dict(t=t, response_s=ack['response_latency_s'], ownership_s=ack['ownership_latency_s'])

    def heartbeat_idle(self):
        self.double.send(cmd='mode', mode='idle')
        self.double.send(cmd='heartbeat', on=True)

    def both_held(self):
        self.coordinator_stop()
        self.watchdog_stop()
        wait(lambda: set(self.sources()) == {YIELD, WATCHDOG}, 3., 'both sources in the gate')

    def assert_armed(self, *sources):
        for source in sources:
            assert self.bridge_state(source) == 'ARMED', (source, self.status(f'bridge_{source}'))


@pytest.fixture(scope='module')
def rig(tmp_path_factory):
    logs = Path(os.environ.get('STOP_BRIDGE_LOGS') or tmp_path_factory.mktemp('stop_bridge_bench'))
    r = Rig(logs)
    try:
        yield r
    finally:
        r.close()
        path = os.environ.get('STOP_BRIDGE_REPORT')
        if path:
            Path(path).write_text(json.dumps(REPORT, indent=1, default=str))


# ===================================================================== normal operation
def test_normal_stop_ownership_and_operator_release(rig):
    rig.fresh()
    rig.assert_armed('yield', 'watchdog')
    y = rig.coordinator_stop()
    assert rig.sources() == [YIELD]
    rig.double.send(cmd='want', stop=False)              # operator-confirmed release (scene checked)
    wait(lambda: rig.double_status().get('released'), 5., 'coordinator release confirmed')
    yr = rig.double_status()['stop_acknowledgment']
    assert rig.sources() == []
    w = rig.watchdog_stop()
    assert rig.sources() == [WATCHDOG]
    rig.heartbeat_idle()
    time.sleep(1.)
    assert rig.sources() == [WATCHDOG], 'the watchdog never releases on its own without the operator'
    tr = time.time()
    assert rig.reset_supervisor().success
    wait(lambda: rig.sources() == [], 5., 'watchdog released after operator reset')
    wait(lambda: rig.sup().get('stop_held_in_gate') is False, 3., 'supervisor sees its release')
    rig.assert_armed('yield', 'watchdog')
    assert not rig.double_status()['faults'] and not rig.sup()['stop_acknowledgment']['faults']
    calls = {s: [(c['stop'], c['request_source']) for c in rig.bridges[s].gate_calls()] for s in rig.bridges}
    assert calls == {'yield': [(True, YIELD), (False, YIELD)], 'watchdog': [(True, WATCHDOG), (False, WATCHDOG)]}
    record('normal', coordinator_stop=y, coordinator_release=dict(response_s=yr['response_latency_s'],
                                                                  ownership_s=yr['ownership_latency_s']),
           watchdog_stop=w, watchdog_release_after_reset_s=round(rig.gate_hist[-1][0] - tr, 3),
           gate_calls=calls)


def test_simultaneous_requests_and_source_isolation(rig):
    rig.fresh()
    rig.double.send(cmd='mode', mode='stopping')
    time.sleep(.3)
    rig.double.send(cmd='heartbeat', on=False)            # the supervisor stops ~0.5 s later ...
    time.sleep(.45)
    rig.double.send(cmd='want', stop=True)                # ... while the coordinator stops too
    wait(lambda: set(rig.sources()) == {YIELD, WATCHDOG}, 5., 'both sources listed')
    wait(lambda: rig.double_status().get('hold_confirmed') and rig.sup().get('stop_held_in_gate'), 5., 'both confirmed')
    calls = {s: rig.bridges[s].gate_calls() for s in rig.bridges}
    gap = abs(calls['yield'][0]['t'] - calls['watchdog'][0]['t'])
    # The watchdog releases ONLY its own source (adoption: the coordinator is back and holds its stop).
    rig.double.send(cmd='mode', mode='stopping')
    rig.double.send(cmd='heartbeat', on=True)
    wait(lambda: rig.sources() == [YIELD], 6., 'watchdog released its own source only')
    hold(lambda: rig.sources() == [YIELD], 1., 'the coordinator source stays in the gate')
    # The yield bridge refuses the watchdog's source string from its own (legitimate) client.
    t2 = time.time()
    rig.double.send(cmd='raw', stop=False, source=WATCHDOG)
    wait(lambda: rig.bridge_state('yield') == 'DISARMED-FAULT', 3., 'yield bridge faults on a foreign source')
    raw = wait(lambda: [r for r in rig.double_status().get('raw', []) if r['result']], 3., 'raw answer')[-1]
    assert raw['result']['success'] is False and raw['result']['message'].startswith(B.NOT_SENT)
    assert not rig.bridges['yield'].gate_calls(since=t2), 'no gate call for the foreign source'
    hold(lambda: rig.sources() == [YIELD], 1., 'gate unchanged')
    rig.assert_armed('watchdog')
    record('simultaneous_and_isolation', gate_call_gap_s=round(gap, 3),
           yield_ack=rig.double_status()['stop_acknowledgment']['response_latency_s'],
           foreign_source_answer=raw['result'], yield_bridge_fault=rig.status('bridge_yield')['latched_fault'])


# ===================================================================== B1 unauthorized requests
def test_b1_unauthorized_clients(rig):
    rig.fresh()
    t = time.time()
    procs = []
    for source, request_source in (('yield', YIELD), ('watchdog', WATCHDOG)):
        procs.append(subprocess.Popen(
            ['ros2', 'service', 'call', B.replica_service(source), 'tier4_control_msgs/srv/SetStop',
             f'{{stop: false, request_source: {request_source}}}'], env=localhost_env(REP),
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT))
    outputs = [p.communicate(timeout=30)[0].decode() for p in procs]
    for source in ('yield', 'watchdog'):
        wait(lambda s=source: rig.bridge_state(s) == 'DISARMED-FAULT', 5., f'{source} bridge faults on a foreign client')
        assert not rig.bridges[source].gate_calls(since=t)
        assert 'identity' in rig.status(f'bridge_{source}')['latched_fault'] or \
            'client' in rig.status(f'bridge_{source}')['latched_fault']
    assert all('success=False' in o or 'not sent' in o or 'waiting for service' in o for o in outputs), outputs
    assert rig.gate_changes_since(t) == []
    record('b1_unauthorized_clients', faults={s: rig.status(f'bridge_{s}')['latched_fault'] for s in ('yield', 'watchdog')},
           cli_answers=[o.strip().splitlines()[-1][:200] for o in outputs])


def test_b1_impostor_writer_node_prevents_arming(rig):
    """A second participant naming itself emergency_yield, with a client of the yield bridge service."""
    rig.fresh(bridges=(), arm=None)
    impostor = rig.replica.node('emergency_yield')
    impostor.create_client(SetStop, B.replica_service('yield'))
    try:
        bridge = rig.start_bridge('yield')
        time.sleep(3.)
        state = rig.status('bridge_yield')
        assert state['state'] == 'DISARMED' and not state['arm_conditions']['A6_identity']['ok']
        assert not bridge.gate_calls()
        record('b1_impostor_prevents_arming', A6=state['arm_conditions']['A6_identity']['detail'])
    finally:
        rig.replica.remove(impostor)


# ===================================================================== B2 crash and freeze
@pytest.mark.parametrize('repeat', range(int(os.environ.get('STOP_BRIDGE_B2_REPEATS', '1'))))
@pytest.mark.parametrize('order', [('V', 'R'), ('R', 'V')])
def test_b2_bridge_crash_mid_hold_never_releases(rig, order, repeat):
    rig.fresh()
    rig.both_held()
    t = time.time()
    for source, half in zip(('yield', 'watchdog'), order):
        rig.bridges[source].kill(half)
    for source in ('yield', 'watchdog'):
        wait(lambda s=source: not rig.bridges[s].alive(), 5., f'{source} bridge supervisor exits (fail closed)')
        assert rig.bridges[source].p.returncode == 1
    # Operator attempts a release: no path exists, nothing is sent and the gate keeps both flags.
    rig.double.send(cmd='want', stop=False)
    rig.heartbeat_idle()
    rig.reset_supervisor()
    hold(lambda: set(rig.sources()) == {YIELD, WATCHDOG}, 3., 'both flags kept after the crash')
    assert [h for h in rig.gate_changes_since(t)] == []
    for source in ('yield', 'watchdog'):
        assert not [c for c in rig.bridges[source].gate_calls(since=t) if c['stop'] is False]
    record('b2_crash', order=order, repeat=repeat, exits={s: rig.bridges[s].p.returncode for s in rig.bridges},
           coordinator_error=rig.double_status().get('error'), supervisor_error=rig.sup().get('stop_request_error'))


def test_b2_bridge_freeze_disarms_and_refuses(rig):
    rig.fresh()
    rig.both_held()
    t = time.time()
    rig.bridges['yield'].kill('V', signal.SIGSTOP)
    rig.bridges['watchdog'].kill('R', signal.SIGSTOP)
    wait(lambda: rig.bridges['yield'].disarmed_at(), 3., 'yield BRIDGE-R disarms (BRIDGE-V silent)')
    detect_y = rig.bridges['yield'].disarmed_at() - t
    time.sleep(1.5)
    rig.bridges['yield'].kill('V', signal.SIGCONT)
    rig.bridges['watchdog'].kill('R', signal.SIGCONT)
    wait(lambda: rig.bridge_state('watchdog') == 'DISARMED-FAULT', 3., 'watchdog bridge faulted after its freeze')
    vlog = rig.bridges['watchdog'].v_events()
    hold(lambda: set(rig.sources()) == {YIELD, WATCHDOG}, 2., 'flags unchanged')
    assert rig.gate_changes_since(t) == []
    for source in ('yield', 'watchdog'):
        assert not rig.bridges[source].gate_calls(since=t)
    record('b2_freeze', yield_v_frozen_disarm_s=round(detect_y, 3),
           watchdog_fault=rig.status('bridge_watchdog')['latched_fault'],
           watchdog_v_state=(rig.status('bridge_watchdog')['vehicle_half'] or {}).get('fault'), v_events=len(vlog))


# ===================================================================== B3 delayed and in-flight releases
def test_b3_release_queued_at_a_frozen_bridge_is_never_applied(rig):
    """Delayed release requests: (a) one waiting in pipe A while BRIDGE-V is frozen, (b) one waiting in
    BRIDGE-R's DDS queue while BRIDGE-R is frozen. Both arrive after the bridge disarmed; neither reaches the gate."""
    rig.fresh()
    rig.coordinator_stop()
    time.sleep(1.2)                                       # the writer's F5 policy: at most one request per second
    t = time.time()
    y = rig.bridges['yield']
    y.kill('V', signal.SIGSTOP)
    rig.double.send(cmd='want', stop=False)               # operator release while BRIDGE-V is frozen
    try:
        wait(lambda: [e for e in y.r_events('forward') if e['stop'] is False], .45, 'release forwarded into pipe A '
             'before BRIDGE-R notices the silence')
        wait(y.disarmed_at, 3., 'yield BRIDGE-R disarms while BRIDGE-V is silent')
        time.sleep(1.5)
    finally:
        y.kill('V', signal.SIGCONT)
    wait(lambda: y.v_events('not_sent'), 3., 'BRIDGE-V refuses the queued release when it resumes')
    reason = y.v_events('not_sent')[-1]['reason']
    assert not [c for c in y.gate_calls(since=t) if c['stop'] is False]
    wait(lambda: 'release_response_timeout' in rig.double_status().get('faults', {}), 3., 'coordinator fault')
    d = rig.double_status()
    assert not d['released'] and d['outcome_unknown'] and rig.sources() == [YIELD]
    # (b) watchdog
    rig.watchdog_stop()
    t2 = time.time()
    w = rig.bridges['watchdog']
    w.kill('R', signal.SIGSTOP)
    try:
        rig.heartbeat_idle()
        assert rig.reset_supervisor().success             # release request queued at the frozen BRIDGE-R
        time.sleep(2.)
    finally:
        w.kill('R', signal.SIGCONT)
    wait(lambda: rig.bridge_state('watchdog') == 'DISARMED-FAULT', 3., 'watchdog bridge faulted')
    time.sleep(1.)
    assert not [c for c in w.gate_calls(since=t2) if c['stop'] is False]
    assert not w.r_events('forward')[1:], 'only the stop was ever forwarded'
    hold(lambda: set(rig.sources()) == {YIELD, WATCHDOG}, 1., 'both flags kept')
    wait(lambda: 'release_response_timeout' in rig.sup_faults(), 3., 'supervisor fault')
    record('b3_queued_release', yield_v_reason=reason, yield_v_fault=(rig.status('bridge_yield')['vehicle_half'] or {}).get('fault'),
           watchdog_fault=rig.status('bridge_watchdog')['latched_fault'],
           coordinator_faults=list(d['faults']), supervisor_faults=rig.sup_faults())


def test_b3_inflight_release_applied_after_bridge_failure_is_unknown(rig):
    """Failure during an in-flight release: the request is inside the (frozen) gate when BRIDGE-V is killed.
    The gate applies it later; both writers must treat the outcome as unknown, never as a release."""
    rig.fresh()
    rig.coordinator_stop()
    t = time.time()
    os.kill(rig.gate.pid, signal.SIGSTOP)
    try:
        rig.double.send(cmd='want', stop=False)
        wait(lambda: rig.bridges['yield'].gate_calls(since=t), 3., 'release handed to the gate')
        time.sleep(1.2)                                   # past the writer's 1 s response deadline
        rig.bridges['yield'].kill('V')
        wait(lambda: not rig.bridges['yield'].alive(), 5., 'bridge fails closed')
    finally:
        os.kill(rig.gate.pid, signal.SIGCONT)
    try:
        wait(lambda: rig.sources() == [], 5., 'the late release applies inside the gate')
        applied = round(rig.gate_changes_since(t)[-1][0] - t, 3)
    except AssertionError:
        applied = None                               # not applied: also safe (recorded)
    time.sleep(1.)
    d = rig.double_status()
    assert 'release_response_timeout' in d['faults'] and d['outcome_unknown'] and not d['released']
    if applied is not None:
        assert d['own_stop_observed'] is False   # the gate state is seen, but never counted as a release
    record('b3_inflight_release_after_failure', applied_after_s=applied, faults=list(d['faults']),
           released=d['released'], late_responses=d['late_responses'])


def test_b3_delayed_gate_answer_and_missing_answer(rig):
    rig.fresh()
    w = rig.watchdog_stop()
    rig.heartbeat_idle()
    # Delayed: the gate answers the watchdog release 1.5 s late (frozen), within BRIDGE-V's 5 s timeout.
    t = time.time()
    os.kill(rig.gate.pid, signal.SIGSTOP)
    try:
        assert rig.reset_supervisor().success
        wait(lambda: rig.bridges['watchdog'].gate_calls(since=t), 3., 'release handed to the gate')
        time.sleep(1.5)
    finally:
        os.kill(rig.gate.pid, signal.SIGCONT)
    wait(lambda: [e for e in rig.bridges['watchdog'].r_events('answer') if e['stop'] is False], 5.,
         'late gate answer reaches BRIDGE-R')
    late = [e for e in rig.bridges['watchdog'].r_events('answer') if e['stop'] is False][-1]
    wait(lambda: rig.sup()['stop_acknowledgment']['late_responses'], 3., 'supervisor records the late answer')
    sup = rig.sup()
    assert 'release_response_timeout' in rig.sup_faults()
    assert rig.bridge_state('watchdog') == 'ARMED'      # a late but real answer is not a bridge fault
    # Missing: the gate does not answer a coordinator stop for 6 s (> BRIDGE-V's 5 s): uncertain, no answer.
    t2 = time.time()
    os.kill(rig.gate.pid, signal.SIGSTOP)
    try:
        rig.double.send(cmd='want', stop=True)
        wait(lambda: rig.bridges['yield'].gate_calls(since=t2), 3., 'stop handed to the gate')
        wait(lambda: rig.bridge_state('yield') == 'DISARMED-FAULT', 8., 'uncertain outcome disarms the yield bridge')
        missing_detect = rig.bridges['yield'].disarmed_at() - t2
    finally:
        os.kill(rig.gate.pid, signal.SIGCONT)
    wait(lambda: YIELD in rig.sources(), 5., 'the stop applies late in the gate')
    d = rig.double_status()
    assert 'stop_response_timeout' in d['faults'] and d['outcome_unknown']
    assert not [e for e in rig.bridges['yield'].r_events('answer') if e.get('responded')]
    record('b3_delayed_and_missing', watchdog_stop=w, delayed_answer=late,
           supervisor_late=sup['stop_acknowledgment']['late_responses'],
           missing_disarm_after_s=round(missing_detect, 3), yield_fault=rig.bridges['yield'].fault(),
           coordinator_faults=list(d['faults']))


# ===================================================================== B4 duplicate servers
def test_b4_duplicate_set_stop_server_in_vehicle_domain(rig):
    rig.fresh()
    calls = []
    t = time.time()
    rogue = rig.vehicle.node('vehicle_cmd_gate_shadow', '/control')

    def trap(request, response):
        calls.append((request.stop, request.request_source))
        response.status.success = True
        return response
    rogue.create_service(SetStop, '/control/vehicle_cmd_gate/set_stop', trap)
    try:
        for source in ('yield', 'watchdog'):
            wait(lambda s=source: rig.bridges[s].disarmed_at(), 3., f'{source} disarms on a second gate server')
        detect = {s: round(rig.bridges[s].disarmed_at() - t, 3) for s in rig.bridges}
        rig.double.send(cmd='want', stop=True)
        time.sleep(1.5)
        assert calls == [] and rig.sources() == []
        assert not any(rig.bridges[s].gate_calls() for s in rig.bridges)
    finally:
        rig.vehicle.remove(rogue)
    record('b4_duplicate_vehicle_server', disarm_after_s=detect, faults={s: rig.bridges[s].fault() for s in rig.bridges})


def test_b4_duplicate_bridge_service_server_in_replica(rig):
    rig.fresh()
    t = time.time()
    rogue = rig.replica.node('rogue_stop_server')
    rogue.create_service(SetStop, B.replica_service('watchdog'), lambda req, resp: resp)
    try:
        wait(lambda: rig.bridges['watchdog'].disarmed_at(), 3., 'watchdog disarms on a second replica server')
        detect = rig.bridges['watchdog'].disarmed_at() - t
        rig.assert_armed('yield')
    finally:
        rig.replica.remove(rogue)
    record('b4_duplicate_replica_server', disarm_after_s=round(detect, 3), fault=rig.bridges['watchdog'].fault())


# ===================================================================== B5 duplicate status publishers / S2
def test_b5_duplicate_is_stopped_publisher_loss_of_s2_trust(rig):
    rig.fresh()
    rig.coordinator_stop()
    t = time.time()
    rogue = rig.vehicle.node('impostor_gate_state', '/control')
    pub = rogue.create_publisher(IsStopped, '/control/vehicle_cmd_gate/is_stopped', LATCHED)
    impostor = IsStopped(data=False, requested_sources=[])
    impostor.stamp.sec = IMPOSTOR
    pub.publish(impostor)
    try:
        for source in ('yield', 'watchdog'):
            wait(lambda s=source: rig.bridges[s].disarmed_at(), 3., f'{source} disarms on loss of S2 trust')
        detect = {s: round(rig.bridges[s].disarmed_at() - t, 3) for s in rig.bridges}
        time.sleep(.5)
        d = rig.double_status()
        rig.double.send(cmd='want', stop=False)
        time.sleep(1.5)
        assert rig.sources() == [YIELD], 'the real gate keeps the coordinator stop'
        assert not any(c['stop'] is False for s in rig.bridges for c in rig.bridges[s].gate_calls(since=t))
    finally:
        rig.vehicle.remove(rogue)
    record('b5_duplicate_is_stopped', disarm_after_s=detect, faults={s: rig.bridges[s].fault() for s in rig.bridges},
           coordinator_seen_state=d.get('own_stop_observed'), supervisor_gate_unknown=rig.sup().get('gate_state_unknown'))


def test_b5_duplicate_writer_status_publisher(rig):
    rig.fresh()
    t = time.time()
    rogue = rig.replica.node('rogue_status')
    rogue.create_publisher(String, '/v2x/emergency_yield/supervisor/status', LATCHED)
    try:
        wait(lambda: rig.bridges['watchdog'].disarmed_at(), 3., 'watchdog disarms on a second writer status')
        detect = rig.bridges['watchdog'].disarmed_at() - t
        rig.assert_armed('yield')
    finally:
        rig.replica.remove(rogue)
    record('b5_duplicate_writer_status', disarm_after_s=round(detect, 3), fault=rig.bridges['watchdog'].fault())


# ===================================================================== B6 gate restart
def test_b6_gate_restart_disarms_and_nothing_reaches_the_new_gate(rig):
    rig.fresh()
    rig.coordinator_stop()
    t_down = time.time()
    rig.gate.stop()
    t = time.time()
    rig.start_gate()
    for source in ('yield', 'watchdog'):
        wait(lambda s=source: rig.bridges[s].disarmed_at(), 10., f'{source} disarms on gate restart')
    wait(lambda: (rig.status('relay') or {}).get('gate_trusted') is True, 15., 'relay trusts the new gate')
    rig.double.send(cmd='mode', mode='stopping')
    rig.double.send(cmd='heartbeat', on=False)            # the supervisor wants its stop on the new gate
    time.sleep(3.)
    assert not any(rig.bridges[s].gate_calls(since=t) for s in rig.bridges)
    assert all(h[1] == [] for h in rig.gate_changes_since(t))
    assert rig.sup().get('stop_held_in_gate') is not True
    record('b6_gate_restart', disarm_after_gate_shutdown_began_s={s: round(rig.bridges[s].disarmed_at() - t_down, 3)
                                                                  for s in rig.bridges},
           gate_shutdown_s=round(t - t_down, 3), faults={s: rig.bridges[s].fault() for s in rig.bridges},
           supervisor_error=rig.sup().get('stop_request_error'))


# ===================================================================== B7 relay loss
def test_b7_relay_loss_disarms_both(rig):
    rig.fresh()
    t = time.time()
    rig.relay.stop()
    for source in ('yield', 'watchdog'):
        wait(lambda s=source: rig.bridges[s].disarmed_at(), 5., f'{source} disarms on relay loss')
    detect = {s: round(rig.bridges[s].disarmed_at() - t, 3) for s in rig.bridges}
    record('b7_relay_loss', disarm_after_s=detect, faults={s: rig.bridges[s].fault() for s in rig.bridges})


# ===================================================================== B8 arming conditions
def test_b8_each_arming_condition_refuses(rig):
    results = {}

    def refused(source, condition, seconds=3.):
        time.sleep(seconds)
        s = rig.status(f'bridge_{source}')
        assert s['state'] == 'DISARMED', s
        assert not s['arm_conditions'][condition]['ok'], (condition, s['arm_conditions'])
        assert rig.robs.get_subscriptions_info_by_topic(B.request_topic(B.replica_service(source)), no_mangle=True) == []
        results[condition] = s['arm_conditions'][condition]['detail']

    rig.fresh(bridges=(), arm=None)
    b = rig.start_bridge('yield', arm=None)                                  # A1: no authorization
    refused('yield', 'A1_authorization')
    results['A1_no_arm'] = results.pop('A1_authorization')
    b.stop()
    b = rig.start_bridge('yield', arm='run 1')                               # A1: malformed
    refused('yield', 'A1_authorization')
    results['A1_malformed'] = results.pop('A1_authorization')
    b.stop()
    # A2: refused before anything starts.
    out = subprocess.run(['ros2', 'run', 'vehicle_test_tools', 'vehicle_test_stop_bridge', '--source', 'yield',
                          '--vehicle-domain', '5', '--replica-domain', str(REP), '--arm', 'r:a'],
                         env=localhost_env(5), capture_output=True, timeout=30)
    assert out.returncode != 0 and b'operational vehicle domains' in out.stdout + out.stderr
    results['A2_domain_5'] = [line for line in (out.stdout + out.stderr).decode().splitlines()
                              if 'operational' in line][-1][:200]
    env = dict(localhost_env(VEH), ROS_LOCALHOST_ONLY='0')
    out = subprocess.run(['ros2', 'run', 'vehicle_test_tools', 'vehicle_test_stop_bridge', '--source', 'yield',
                          '--vehicle-domain', str(VEH), '--replica-domain', str(REP), '--arm', 'r:a'],
                         env=env, capture_output=True, timeout=30)
    assert out.returncode != 0 and b'ROS_LOCALHOST_ONLY' in out.stdout + out.stderr
    results['A2_not_localhost'] = 'refused: ROS_LOCALHOST_ONLY'
    # A3: no vehicle gate.
    rig.gate.stop()
    rig.gate = None
    b = rig.start_bridge('yield')
    refused('yield', 'A3_vehicle_gate')
    b.stop()
    # A5: supervisor without stop authority (execute_actions false) for the watchdog bridge.
    rig.fresh(bridges=(), arm=None, supervisor=('-p', 'execute_actions:=false'))
    b = rig.start_bridge('watchdog')
    refused('watchdog', 'A5_writer')
    b.stop()
    # A6: the writer's client is absent (no coordinator double).
    rig.fresh(bridges=(), arm=None, double=False)
    b = rig.start_bridge('yield')
    refused('yield', 'A6_identity')
    b.stop()
    # A7: a second instance of the same source: the armed one latches a fault, the second never arms.
    rig.fresh(bridges=('yield',))
    b1 = rig.bridges['yield']
    b2 = Bridge(rig.logs, 'yield', tag='_second')
    try:
        wait(b1.disarmed_at, 5., 'the armed instance faults on a second instance')
        time.sleep(2.)
        assert not b2.r_events('armed') and not b1.gate_calls() and not b2.gate_calls()
        results['A7_second_instance'] = b1.r_events('disarmed')[0]['fault']
    finally:
        b2.stop()
    # A4: relay down.
    rig.fresh(bridges=(), arm=None)
    rig.relay.stop()
    b = rig.start_bridge('yield')
    refused('yield', 'A4_relay_gate_trust')
    b.stop()
    record('b8_arming', conditions=results)


# ===================================================================== B9 inventory
def test_b9_vehicle_domain_inventory(rig):
    rig.fresh()
    nodes = rig.vehicle_nodes()
    bridges = [n for n in nodes if n.startswith('_vehicle_test_stop_bridge_')]
    assert len(bridges) == 2, nodes
    inventory = {}
    for name in bridges:
        ns = '/'
        inventory[name] = dict(
            publishers=[t for t, _ in rig.vobs.get_publisher_names_and_types_by_node(name, ns)],
            subscriptions=[t for t, _ in rig.vobs.get_subscriber_names_and_types_by_node(name, ns)],
            services=[t for t, _ in rig.vobs.get_service_names_and_types_by_node(name, ns)],
            clients=[t for t, _ in rig.vobs.get_client_names_and_types_by_node(name, ns)])
        assert inventory[name] == dict(publishers=[], subscriptions=[], services=[], clients=[B.GATE_SERVICE]), inventory
    taps = [n for n in nodes if n.startswith(V.TAP_PREFIX)]
    assert len(taps) == 1
    tap_pubs = rig.vobs.get_publisher_names_and_types_by_node(taps[0], '/')
    assert tap_pubs == []
    expected = {'vehicle_cmd_gate', 'bench_vehicle_observer'} | set(bridges) | set(taps)
    assert set(nodes) == expected, nodes
    record('b9_inventory', vehicle_nodes=nodes, bridge_endpoints=inventory)


# ===================================================================== B10 latency and ordering
@pytest.mark.skipif(os.environ.get('STOP_BRIDGE_B10') != '1', reason='1000-request series: STOP_BRIDGE_B10=1')
def test_b10_latency_and_ordering(rig, tmp_path):
    rig.fresh(bridges=('yield',))
    # Direct baseline: the same gate, called from the vehicle domain by a test client (no bridge).
    client = rig.vobs.create_client(SetStop, B.GATE_SERVICE)
    assert client.wait_for_service(5.)
    direct = []
    for i in range(200):
        done = []
        t0 = time.monotonic()
        f = client.call_async(SetStop.Request(stop=i % 2 == 0, request_source='bench_direct_baseline'))
        f.add_done_callback(lambda _f: done.append(time.monotonic()))
        wait(lambda: done, 3., 'direct call')
        direct.append(done[0] - t0)
        time.sleep(.05)
    rig.vobs.destroy_client(client)
    time.sleep(1.)
    out = tmp_path / 'burst.json'
    n = int(os.environ.get('STOP_BRIDGE_B10_N', '1000'))
    rig.double.send(cmd='burst', n=n, period=.26, out=str(out))
    wait(lambda: out.exists(), n * .3 + 60., 'burst done')
    burst = json.loads(out.read_text())
    assert all(r['result'] and r['result'].get('success') is True for r in burst), [r for r in burst if not r['result']][:3]
    answers = [e for e in rig.bridges['yield'].r_events('answer') if e['outcome'] == 'answered']
    added = sorted(e['total_s'] - e['call_s'] for e in answers)
    e2e = sorted(r['latency_s'] for r in burst)
    calls = [c['id'] for c in rig.bridges['yield'].gate_calls()]
    assert calls == sorted(calls) and len(calls) == n
    assert rig.bridge_state('yield') == 'ARMED'

    def pct(values, q):
        return round(values[min(len(values) - 1, int(q * len(values)))], 5)
    added_p99 = pct(added, .99)
    record('b10_latency', n=n, added_s=dict(p50=pct(added, .5), p99=added_p99, max=round(added[-1], 5)),
           writer_end_to_end_s=dict(p50=pct(e2e, .5), p99=pct(e2e, .99), max=round(e2e[-1], 5)),
           direct_gate_s=dict(p50=round(statistics.median(direct), 5), p99=pct(sorted(direct), .99)),
           ordered=True)
    assert added_p99 < .05, added_p99


# ===================================================================== B12 independence / common cause
@pytest.mark.parametrize('failed,half', [('yield', 'V'), ('watchdog', 'R'), ('yield', 'freeze_R')])
def test_b12_one_bridge_failure_does_not_block_the_other(rig, failed, half):
    rig.fresh()
    other = 'watchdog' if failed == 'yield' else 'yield'
    if half == 'freeze_R':
        rig.bridges[failed].kill('R', signal.SIGSTOP)
    else:
        rig.bridges[failed].kill(half)
    try:
        time.sleep(1.5)
        rig.assert_armed(other)
        result = rig.watchdog_stop() if other == 'watchdog' else rig.coordinator_stop()
        expected = WATCHDOG if other == 'watchdog' else YIELD
        assert expected in rig.sources()
    finally:
        if half == 'freeze_R':
            rig.bridges[failed].kill('R', signal.SIGCONT)
    record('b12_independence', failed=f'{failed} {half}', other=other, stop=result)


def test_common_cause_both_bridges_fail(rig):
    """Both bridges killed together. While stops are held the flags stay (safe side); before a stop is
    requested, no stop is possible at all (the hazardous direction the design compensates operationally)."""
    rig.fresh()
    rig.both_held()
    t = time.time()
    rig.bridges['yield'].kill('V')
    rig.bridges['watchdog'].kill('V')
    for source in ('yield', 'watchdog'):
        wait(lambda s=source: not rig.bridges[s].alive(), 5., f'{source} bridge exits')
    hold(lambda: set(rig.sources()) == {YIELD, WATCHDOG}, 3., 'held flags stay')
    assert rig.gate_changes_since(t) == []
    held_case = dict(exits={s: rig.bridges[s].p.returncode for s in rig.bridges})
    # Before any stop: both paths gone, a stop is impossible; both writers report it.
    rig.fresh()
    t = time.time()
    rig.bridges['yield'].kill('V')
    rig.bridges['watchdog'].kill('V')
    for source in ('yield', 'watchdog'):
        wait(lambda s=source: not rig.bridges[s].alive(), 5., f'{source} bridge exits')
    rig.double.send(cmd='want', stop=True)
    rig.double.send(cmd='mode', mode='stopping')
    time.sleep(.3)
    rig.double.send(cmd='heartbeat', on=False)
    time.sleep(3.)
    assert rig.sources() == []
    d, s = rig.double_status(), rig.sup()
    assert 'unavailable' in (d.get('error') or '') and s.get('alarm') is True and s.get('stop_held_in_gate') is not True
    record('common_cause', held=held_case, before_stop=dict(coordinator_error=d.get('error'),
                                                            supervisor_level=s.get('level'),
                                                            supervisor_message=s.get('message'),
                                                            supervisor_error=s.get('stop_request_error')))
