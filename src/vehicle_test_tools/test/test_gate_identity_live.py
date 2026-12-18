"""H2 S2, live: gate identity through the installed context relay, isolated domains only.

  EMULATED VEHICLE domain 160 (localhost): this test plays the command gate's is_stopped
      publisher (normal, missing, duplicate, replaced, restarted, wrong QoS) and a counting
      set_stop trap; nothing else runs there except the relay's subscribe-only tap.
  -> vehicle_test_context_relay (installed): tap, OS pipe, mirror
  REPLICA domain 161 (localhost): the mirror, a read-only observer and the installed, unchanged
      yield supervisor (cuip_v2x_emergency_yield, execute_actions false: it never requests a stop)
      as an independent consumer of the gate state.
  Shadow domain 162 must merely be empty (the relay probes it).

Never uses domain 5, Autoware, a physical actuator or any network interface but loopback.
Each is_stopped sample carries a unique stamp.sec marker, so stale or foreign samples are visible.
"""
import json
import os
import re
import signal
import subprocess
import threading
import time
from pathlib import Path

import pytest
from rclpy.context import Context
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from std_msgs.msg import String
from tier4_control_msgs.msg import IsStopped
from tier4_control_msgs.srv import SetStop

from vehicle_test_tools import gate_identity as G
from vehicle_test_tools import vehicle_shadow as V
from test_ros_e2e import wait

VEHICLE, REPLICA, SHADOW = 160, 161, 162
WATCHDOG = 'cuip_v2x_emergency_yield_watchdog'
LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
VOLATILE = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE)
BEST_EFFORT_TL = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                            durability=DurabilityPolicy.TRANSIENT_LOCAL)
SUPERVISOR_STATUS = '/v2x/emergency_yield/supervisor/status'
FOREIGN = {900: 'impostor', 901: 'volatile', 902: 'best effort'}   # markers that must never reach the replica
REPORT = {}


def localhost_env(domain):
    env = {k: v for k, v in os.environ.items() if k != 'CYCLONEDDS_URI'}
    env.update(ROS_DOMAIN_ID=str(domain), ROS_LOCALHOST_ONLY='1')
    return env


def msg(marker, sources=(WATCHDOG,)):
    m = IsStopped(data=bool(sources), requested_sources=list(sources))
    m.stamp.sec = marker
    return m


class Domain:
    """One rclpy context on an isolated domain, spun in a background thread."""
    def __init__(self, domain):
        self.ctx = Context()
        self.ctx.init(args=[], domain_id=domain)
        self.executor = MultiThreadedExecutor(context=self.ctx)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.nodes = []
        self.thread.start()

    def node(self, name, namespace=''):
        node = Node(name, namespace=namespace, context=self.ctx, enable_rosout=False,
                    start_parameter_services=False)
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


class Replica:
    """Read-only replica observer plus the installed yield supervisor (no stop authority)."""
    def __init__(self, log):
        self.domain = Domain(REPLICA)
        self.node = self.domain.node('s2_replica_observer')
        self.relay, self.supervisor, self.all_markers = None, None, []
        self.node.create_subscription(String, V.RELAY_STATUS, self.on_relay, LATCHED)
        self.node.create_subscription(String, SUPERVISOR_STATUS, self.on_supervisor, 10)
        # Continuous listener: every is_stopped sample the replica ever sees, from any session.
        self.node.create_subscription(IsStopped, G.GATE_TOPIC, lambda m: self.all_markers.append(m.stamp.sec),
                                      LATCHED)
        self.process = subprocess.Popen(
            ['ros2', 'run', 'cuip_v2x_emergency_yield', 'yield_supervisor', '--ros-args', '-p',
             'execute_actions:=false'], env=localhost_env(REPLICA), stdin=subprocess.DEVNULL,
            stdout=log, stderr=subprocess.STDOUT, start_new_session=True)

    def on_relay(self, m):
        self.relay = json.loads(m.data)

    def on_supervisor(self, m):
        self.supervisor = json.loads(m.data)

    def gate_publishers(self):
        return self.node.get_publishers_info_by_topic(G.GATE_TOPIC)

    def gate_gid(self):
        pubs = self.gate_publishers()
        return bytes(pubs[0].endpoint_gid).hex() if len(pubs) == 1 and pubs[0].node_name == V.MIRROR_NODE else None

    def latched(self, seconds=3.):
        """The latched gate state, read by a FRESH subscription (what a new reader would get)."""
        got = []
        sub = self.node.create_subscription(IsStopped, G.GATE_TOPIC, lambda m: got.append(m.stamp.sec), LATCHED)
        try:
            deadline = time.monotonic() + seconds
            while time.monotonic() < deadline and not got:
                time.sleep(.02)
        finally:
            self.node.destroy_subscription(sub)
        return got[-1] if got else None

    def trust(self):
        return (self.relay or {}).get('gate_trust') or {}

    def close(self):
        if self.process.poll() is None:
            os.killpg(self.process.pid, signal.SIGINT)
            try:
                self.process.wait(timeout=10.)
            except subprocess.TimeoutExpired:
                os.killpg(self.process.pid, signal.SIGKILL)
        self.domain.close()


class Relay:
    def __init__(self, log_path):
        self.log_path = Path(log_path)
        start = self.log_path.stat().st_size if self.log_path.exists() else 0
        self.log = open(log_path, 'ab')
        self.process = subprocess.Popen(
            ['ros2', 'run', 'vehicle_test_tools', 'vehicle_test_context_relay', '--vehicle-domain', str(VEHICLE),
             '--replica-domain', str(REPLICA), '--shadow-domain', str(SHADOW)],
            env=localhost_env(VEHICLE), stdin=subprocess.DEVNULL, stdout=self.log, stderr=subprocess.STDOUT,
            start_new_session=True, cwd=str(self.log_path.parent))
        pattern = re.compile(r'tap pid (\d+).*mirror pid (\d+)')

        def new_text():
            return self.log_path.read_bytes()[start:].decode(errors='replace')
        wait(lambda: pattern.findall(new_text()) or self.process.poll() is not None, 45.)
        found = pattern.findall(new_text())
        assert found and self.process.poll() is None, new_text()
        self.tap, self.mirror = (int(x) for x in found[-1])

    def close(self):
        if self.process.poll() is None:
            os.killpg(self.process.pid, signal.SIGINT)
            try:
                self.process.wait(timeout=10.)
            except subprocess.TimeoutExpired:
                os.killpg(self.process.pid, signal.SIGKILL)
        for pid in (self.tap, self.mirror):
            try:
                os.kill(pid, signal.SIGCONT)
                os.kill(pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
        self.log.close()


def domain_nodes(domain):
    return subprocess.run(['ros2', 'node', 'list', '--no-daemon'], env=localhost_env(domain),
                          capture_output=True, timeout=30, check=False).stdout.decode().split()


@pytest.fixture
def stack(tmp_path):
    for domain in (VEHICLE, REPLICA, SHADOW):
        out = domain_nodes(domain)
        assert not out, f'isolated test domain {domain} is not empty: {out}'
    vehicle = Domain(VEHICLE)
    observer = vehicle.node('s2_vehicle_observer')
    stop_calls = []

    def trap(request, response):
        stop_calls.append((request.stop, request.request_source))
        response.status.success = False
        return response
    trap_node = vehicle.node('s2_set_stop_trap', '/control')
    trap_node.create_service(SetStop, '/control/vehicle_cmd_gate/set_stop', trap)
    state = dict(vehicle=vehicle, observer=observer, stop_calls=stop_calls, tmp=tmp_path, relay=None, replica=None,
                 test_nodes={'s2_vehicle_observer', 's2_set_stop_trap', 'vehicle_cmd_gate', 'impostor'})
    try:
        yield state
    finally:
        if state['replica']:
            state['replica'].close()
        if state['relay']:
            state['relay'].close()
        vehicle.close()


def vehicle_gid(observer, node_name):
    pubs = [p for p in observer.get_publishers_info_by_topic(G.GATE_TOPIC) if p.node_name == node_name]
    return bytes(pubs[0].endpoint_gid).hex() if len(pubs) == 1 else None


def supervisor_check(rep, r, predicate, details, seconds=10.):
    """Gate-state checks of the installed supervisor apply only to a supervisor with gate trust
    (yield >= 7bccd21: status key gate_state_unknown). The relay checks never depend on it."""
    wait(lambda: rep.supervisor is not None, 15., details)
    if 'gate_state_unknown' not in rep.supervisor:
        r['supervisor_gate_trust_checks'] = 'not applicable: installed yield supervisor predates gate trust (7bccd21)'
        return
    r['supervisor_gate_trust_checks'] = 'applied'
    wait(predicate, seconds, details)


def timed(predicate, seconds=10., detail=lambda: ''):
    start = time.monotonic()
    wait(predicate, seconds, detail)
    return round(time.monotonic() - start, 3)


def check_vehicle_domain_untouched(s):
    """No output to the emulated vehicle domain: the tap owns no publisher, client or service and
    subscribes only to context topics; every vehicle-domain publisher is this test's; the set_stop
    trap was never called."""
    observer = s['observer']
    names = {n for n, _ in observer.get_node_names_and_namespaces()}
    taps = {n for n in names if n.startswith(V.TAP_PREFIX)}
    assert len(taps) <= 1 and names - taps <= s['test_nodes'], names
    for tap in taps:
        assert observer.get_publisher_names_and_types_by_node(tap, '/') == []
        assert observer.get_client_names_and_types_by_node(tap, '/') == []
        assert observer.get_service_names_and_types_by_node(tap, '/') == []
    # This process's own DDS participant (GUID prefix = first 12 GID bytes). An endpoint whose node
    # name the graph has not (yet) mapped is accepted only if it is in this participant: the tap,
    # a separate process, has its own participant and is never excused by this.
    own = {bytes(e.endpoint_gid)[:12] for e in observer.get_publishers_info_by_topic('/parameter_events')
           if e.node_name == 's2_vehicle_observer'}
    assert len(own) == 1

    def ours(endpoint):
        return endpoint.node_name in s['test_nodes'] or (
            endpoint.node_name == '_NODE_NAME_UNKNOWN_' and bytes(endpoint.endpoint_gid)[:12] in own)
    tap_prefixes = set()
    for topic, _ in observer.get_topic_names_and_types():
        for endpoint in observer.get_subscriptions_info_by_topic(topic):
            if endpoint.node_name in taps:
                tap_prefixes.add(bytes(endpoint.endpoint_gid)[:12])
    assert not tap_prefixes & own
    for topic, _ in observer.get_topic_names_and_types():
        for endpoint in observer.get_publishers_info_by_topic(topic):
            assert ours(endpoint), (topic, endpoint.node_name, bytes(endpoint.endpoint_gid).hex())
        for endpoint in observer.get_subscriptions_info_by_topic(topic):
            assert ours(endpoint) or (endpoint.node_name in taps and topic in V.CONTEXT_TOPICS), \
                (topic, endpoint.node_name)
    assert s['stop_calls'] == []


def test_gate_identity_through_the_relay(stack):
    s, rep = stack, None
    vehicle, observer = s['vehicle'], s['observer']
    s['relay'] = Relay(s['tmp']/'relay.log')
    s['replica'] = rep = Replica(open(s['tmp']/'supervisor.log', 'ab'))
    r = {}

    def details():
        return dict(trust=rep.trust(), relay_ok=(rep.relay or {}).get('ok'),
                    supervisor={k: (rep.supervisor or {}).get(k) for k in ('gate_state_unknown', 'gate_watchdog_source')},
                    replica_gate=[(p.node_name, bytes(p.endpoint_gid).hex()[:12]) for p in rep.gate_publishers()],
                    relay_log=Path(s['tmp']/'relay.log').read_text()[-2000:])

    def withdrawn(words):
        return lambda: (not rep.gate_publishers() and not rep.trust().get('trusted')
                        and words in str(rep.trust().get('reason')))

    def sup_unknown():
        sup = rep.supervisor or {}
        return sup.get('gate_state_unknown') and sup.get('gate_watchdog_source') is None

    # 0. No gate in the vehicle domain: relay healthy (shadow unchanged), gate state withdrawn.
    wait(lambda: rep.relay and rep.relay.get('ok'), 20., details)
    wait(withdrawn('no gate is_stopped publisher'), 10., details)
    for topic in V.CONTEXT_TOPICS:
        if topic != G.GATE_TOPIC:
            assert [p.node_name for p in rep.node.get_publishers_info_by_topic(topic)] == [V.MIRROR_NODE], topic

    # 1. Normal operation: one trusted gate publisher.
    gate = vehicle.node('vehicle_cmd_gate', '/control')
    pub_a = gate.create_publisher(IsStopped, G.GATE_TOPIC, LATCHED)
    pub_a.publish(msg(1))
    r['normal_open_s'] = timed(lambda: rep.gate_gid(), 10., details)
    r1 = rep.gate_gid()
    gid_a = vehicle_gid(observer, 'vehicle_cmd_gate')
    wait(lambda: rep.trust().get('vehicle_gid') == gid_a and rep.latched() == 1, 10., details)
    supervisor_check(rep, r, lambda: rep.supervisor.get('gate_watchdog_source') is True
                     and not rep.supervisor.get('gate_state_unknown'), details)
    pub_a.publish(msg(2, ()))
    wait(lambda: rep.latched() == 2, 10., details)
    supervisor_check(rep, r, lambda: rep.supervisor.get('gate_watchdog_source') is False, details)
    assert rep.gate_gid() == r1                  # same session, same replica publisher
    pub_a.publish(msg(3))
    wait(lambda: rep.latched() == 3, 10., details)

    # 2. Duplicate publisher: trust lost, replica publisher withdrawn, nothing from either forwarded.
    impostor = vehicle.node('impostor')
    pub_d = impostor.create_publisher(IsStopped, G.GATE_TOPIC, LATCHED)
    pub_d.publish(msg(900, ()))                  # a would-be release from a foreign publisher
    r['duplicate_withdraw_s'] = timed(withdrawn('2 gate is_stopped publishers'), 10., details)
    supervisor_check(rep, r, sup_unknown, details)
    pub_a.publish(msg(4, ()))                    # the real gate changes while untrusted
    time.sleep(1.5)
    assert not rep.gate_publishers(), details()
    impostor.destroy_publisher(pub_d)
    r['duplicate_recover_s'] = timed(lambda: rep.gate_gid() is not None, 10., details)
    r2 = rep.gate_gid()
    assert r2 != r1
    wait(lambda: rep.latched() == 4, 10., details)   # the gate's CURRENT state, via a fresh tap reader
    supervisor_check(rep, r, lambda: rep.supervisor.get('gate_watchdog_source') is False
                     and not rep.supervisor.get('gate_state_unknown'), details)

    # 3. Incorrect QoS as the only publisher: never trusted, never forwarded.
    gate.destroy_publisher(pub_a)
    r['missing_withdraw_s'] = timed(withdrawn('no gate is_stopped publisher'), 10., details)
    supervisor_check(rep, r, sup_unknown, details)
    for marker, profile, words in ((901, VOLATILE, 'not TRANSIENT_LOCAL'), (902, BEST_EFFORT_TL, 'not RELIABLE')):
        wrong = gate.create_publisher(IsStopped, G.GATE_TOPIC, profile)
        wait(withdrawn(words), 10., details)
        for _ in range(10):
            wrong.publish(msg(marker))
            time.sleep(.1)
        assert not rep.gate_publishers(), details()
        gate.destroy_publisher(wrong)
        wait(withdrawn('no gate is_stopped publisher'), 10., details)

    # 4. Gate restart: a new gate node and publisher (new GID) -> a new replica publisher.
    vehicle.remove(gate)
    gate = vehicle.node('vehicle_cmd_gate', '/control')
    pub_b = gate.create_publisher(IsStopped, G.GATE_TOPIC, LATCHED)
    pub_b.publish(msg(5, ()))                    # a restarted gate: empty source map
    r['restart_open_s'] = timed(lambda: rep.gate_gid() is not None, 10., details)
    r3 = rep.gate_gid()
    assert r3 not in (r1, r2)
    wait(lambda: rep.latched() == 5 and rep.trust().get('vehicle_gid') == vehicle_gid(observer, 'vehicle_cmd_gate'),
         10., details)

    # 5. Rapid replacement: an old publisher's last sample must not survive into the new session.
    finals = []
    for i in range(10):
        pub_old = gate.create_publisher(IsStopped, G.GATE_TOPIC, LATCHED)
        gate.destroy_publisher(pub_b)            # pub_old is now the only publisher
        pub_old.publish(msg(1000 + i))
        time.sleep(.02 * (i % 3))
        pub_b = gate.create_publisher(IsStopped, G.GATE_TOPIC, LATCHED)
        gate.destroy_publisher(pub_old)          # replaced: pub_b is the only publisher
        pub_b.publish(msg(2000 + i, ()))
        wait(lambda: rep.trust().get('vehicle_gid') == vehicle_gid(observer, 'vehicle_cmd_gate')
             and rep.latched(1.) == 2000 + i, 10., details)
        time.sleep(.5)
        finals.append(rep.latched())
    assert finals == [2000 + i for i in range(10)], finals

    # 6. Isolation: foreign samples never reached the replica, nothing reached the vehicle domain.
    time.sleep(1.)
    assert not set(rep.all_markers) & set(FOREIGN), rep.all_markers
    check_vehicle_domain_untouched(s)
    tap = rep.trust().get('tap') or {}
    r.update(replica_gids=[r1, r2, r3], sessions=rep.trust().get('highest_session'),
             tap_counters={k: tap.get(k) for k in ('sessions_closed', 'dropped_old_reader', 'dropped_graph_mismatch',
                                                    'stalls')},
             mirror_counters={k: rep.trust().get(k) for k in ('publishers_created', 'withdrawals', 'forwarded',
                                                              'dropped_other_session', 'dropped_no_publisher')},
             replica_markers_seen=sorted(set(rep.all_markers)), relay_ok=rep.relay.get('ok'))
    REPORT['sequence'] = r
    write_report()


def test_relay_interruption_stall_and_recovery(stack):
    s = stack
    vehicle, observer = s['vehicle'], s['observer']
    gate = vehicle.node('vehicle_cmd_gate', '/control')
    pub = gate.create_publisher(IsStopped, G.GATE_TOPIC, LATCHED)
    pub.publish(msg(11))
    s['relay'] = relay = Relay(s['tmp']/'relay.log')
    s['replica'] = rep = Replica(open(s['tmp']/'supervisor.log', 'ab'))
    r = {}

    def details():
        return dict(trust=rep.trust(), relay=(rep.relay or {}).get('error'),
                    replica_gate=[p.node_name for p in rep.gate_publishers()],
                    relay_log=Path(s['tmp']/'relay.log').read_text()[-2000:])
    wait(lambda: rep.gate_gid() and rep.latched() == 11, 20., details)
    r1 = rep.gate_gid()

    # a) Tap stall (SIGSTOP 2.5 s): the mirror withdraws; the gate changes meanwhile; after the
    #    stall the tap opens a new session through a fresh reader: new replica publisher, newest state.
    os.kill(relay.tap, signal.SIGSTOP)
    try:
        r['tap_stall_withdraw_s'] = timed(lambda: not rep.gate_publishers(), 5., details)
        assert [p.node_name for p in rep.node.get_publishers_info_by_topic(V.CONTEXT_TOPICS[0])] == [V.MIRROR_NODE]
        pub.publish(msg(12, ()))
        time.sleep(1.)
    finally:
        os.kill(relay.tap, signal.SIGCONT)
    r['tap_stall_recover_s'] = timed(lambda: rep.gate_gid() is not None, 10., details)
    r2 = rep.gate_gid()
    assert r2 != r1
    wait(lambda: rep.latched() == 12, 10., details)
    wait(lambda: (rep.trust().get('tap') or {}).get('stalls', 0) >= 1, 5., details)

    # b) Mirror stall (SIGSTOP 2.5 s): after it the replica gate state stays withdrawn (a closed
    #    session never reopens) while the rest of the context keeps flowing; recovery = relay restart.
    os.kill(relay.mirror, signal.SIGSTOP)
    try:
        time.sleep(2.5)
        pub.publish(msg(13))
        time.sleep(.2)
    finally:
        os.kill(relay.mirror, signal.SIGCONT)
    r['mirror_stall_withdraw_s'] = timed(lambda: not rep.gate_publishers(), 5., details)
    wait(lambda: 'mirror stalled' in str(rep.trust().get('reason')) or 'closed' in str(rep.trust().get('reason')),
         5., details)
    time.sleep(3.)
    assert not rep.gate_publishers(), details()
    assert rep.relay.get('ok') and [p.node_name for p in rep.node.get_publishers_info_by_topic(
        V.CONTEXT_TOPICS[0])] == [V.MIRROR_NODE]

    # c) Relay interruption: tap killed -> relay fails closed, the replica gate state disappears.
    os.kill(relay.tap, signal.SIGKILL)
    killed_at = time.monotonic()
    relay.process.wait(timeout=15.)
    assert relay.process.returncode == 1
    wait(lambda: not rep.gate_publishers() and not rep.node.get_publishers_info_by_topic(V.CONTEXT_TOPICS[0]),
         15., details)
    pub.publish(msg(14, ()))                     # the gate changes while the relay is down

    # d) Recovery: the relay refuses an occupied replica domain, so the replica stack is stopped
    #    first (as an operator must), then everything restarts and reads the CURRENT gate state.
    rep.close()
    s['replica'] = None
    relay.close()
    wait(lambda: not domain_nodes(REPLICA), 30.)   # the relay's own probe refuses an occupied domain
    s['relay'] = relay = Relay(s['tmp']/'relay.log')
    s['replica'] = rep = Replica(open(s['tmp']/'supervisor.log', 'ab'))
    r['restart_recover_s'] = timed(lambda: rep.gate_gid() is not None, 20., details)
    assert rep.gate_gid() not in (r1, r2)
    wait(lambda: rep.latched() == 14, 10., details)
    supervisor_check(rep, r, lambda: rep.supervisor.get('gate_watchdog_source') is False
                     and not rep.supervisor.get('gate_state_unknown'), details)
    assert 11 not in rep.all_markers and 12 not in rep.all_markers and 13 not in rep.all_markers
    # A SIGKILLed tap stays in the vehicle-domain graph until its DDS lease expires (subscriptions
    # only: no output). Measured, then the strict isolation check runs on the settled graph.
    taps = lambda: {n for n, _ in observer.get_node_names_and_namespaces() if n.startswith(V.TAP_PREFIX)}
    wait(lambda: len(taps()) == 1, 60., taps)
    r['killed_tap_graph_lingering_s'] = round(time.monotonic() - killed_at, 1)
    check_vehicle_domain_untouched(s)
    REPORT['interruption'] = r
    write_report()


def write_report():
    path = os.environ.get('S2_GATE_REPORT')
    if path:
        Path(path).write_text(json.dumps(REPORT, indent=2))
