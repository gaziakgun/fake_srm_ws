"""One-way vehicle-context relay for physical-vehicle SHADOW tests (vehicle_shadow.py).

  vehicle_test_context_relay --vehicle-domain 5 [--replica-domain 192]

The supervisor (this command) joins no DDS domain. It starts two child processes:

* TAP: joins the VEHICLE domain with the shell's unmodified ROS/DDS environment. It holds
  only subscriptions to the fixed CONTEXT topics. Its node has no publisher (rclpy's own
  /parameter_events publisher is replaced by an inert object, so not even a parameter event
  is sent), no client, no service, no parameter services and no rosout. It writes the
  serialized messages, latest value per topic, into its stdout pipe.
* MIRROR: joins the REPLICA domain, localhost only, with no custom DDS configuration. It
  republishes those bytes on the same topic names there and publishes a relay status.

Before starting either child, the supervisor probes the replica and shadow test domains
(localhost, no custom DDS configuration) and refuses to start if any node is already there.

The pipe is the only connection, and it runs vehicle -> replica only: the tap's stdin is
/dev/null and the mirror's stdout is /dev/null. The tap never reads anything; nothing in the replica or shadow domain can reach the vehicle domain. If either
child exits, the other is stopped and the command exits non-zero (fail closed): the
replica context goes stale and the shadow coordinator's own input timeouts apply.

Gate identity (H2 S2, gate_identity.py): /control/vehicle_cmd_gate/is_stopped is relayed only
while the tap sees exactly one trusted gate publisher in the vehicle domain. Each trusted gate
session gets its own reader in the tap and its own publisher in the mirror; loss of trust removes the
mirror's is_stopped publisher. Gate frames (GATE, GATE_DATA) carry the session, in pipe order with
the data. All other context topics are relayed exactly as before.
"""
import argparse
import json
import os
import signal
import struct
import subprocess
import sys
import threading
import time

from . import gate_identity as G
from . import vehicle_shadow as V

MAGIC = b'EYR2'           # EYR1 taps (no gate identity) are refused by this mirror, and vice versa
DATA, STATUS, GATE, GATE_DATA = 0, 1, 2, 3
HEADER = struct.Struct('>4sBBI')
SESSION = struct.Struct('>Q')
MAX_FRAME = 64 * 1024 * 1024
STATUS_PERIOD_S = .5
GATE_INDEX = V.CONTEXT_TOPICS.index(G.GATE_TOPIC)


def frame(kind, index, payload):
    if len(payload) > MAX_FRAME:
        raise ValueError('frame too large')
    return HEADER.pack(MAGIC, kind, index, len(payload)) + payload


def read_frame(stream):
    head = stream.read(HEADER.size)
    if len(head) != HEADER.size:
        raise EOFError('relay pipe closed')
    magic, kind, index, size = HEADER.unpack(head)
    if magic != MAGIC or kind not in (DATA, STATUS, GATE, GATE_DATA) or size > MAX_FRAME or (
            kind == DATA and index >= len(V.CONTEXT)) or (kind in (GATE, GATE_DATA) and index != 0) or (
            kind == GATE_DATA and size <= SESSION.size):
        raise ValueError('corrupt relay frame')
    payload = stream.read(size)
    if len(payload) != size:
        raise EOFError('relay pipe closed mid-frame')
    return kind, index, payload


def gate_data_frame(session, payload):
    return frame(GATE_DATA, 0, SESSION.pack(session) + payload)


def dispatch(kind, index, payload, *, on_status, on_gate_state, on_gate_data, on_data):
    """Route one mirror-side frame. The gate topic travels only in GATE_DATA frames with its
    session; a plain DATA frame for it is a protocol violation (fail closed)."""
    if kind == STATUS:
        return on_status(json.loads(payload))
    if kind == GATE:
        return on_gate_state(json.loads(payload))
    if kind == GATE_DATA:
        (session,) = SESSION.unpack(payload[:SESSION.size])
        return on_gate_data(session, payload[SESSION.size:])
    if index == GATE_INDEX:
        raise ValueError('gate state outside a gate session frame')
    return on_data(index, payload)


def qos(latched):
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    if latched:
        return QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                          durability=DurabilityPolicy.TRANSIENT_LOCAL)
    return QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)


def message_type(name):
    from rosidl_runtime_py.utilities import get_message
    return get_message(name)


def passive_node_class():
    from rclpy.node import Node

    class Inert:
        def publish(self, _msg):
            pass

        def destroy(self):
            pass

    class PassiveNode(Node):
        """Subscriptions only, to the fixed CONTEXT topics."""
        def create_publisher(self, *_a, **_k):
            return Inert()   # also replaces rclpy's internal /parameter_events publisher

        def create_client(self, *_a, **_k):
            raise PermissionError('vehicle tap: service clients are forbidden')

        def create_service(self, *_a, **_k):
            raise PermissionError('vehicle tap: services are forbidden')

        def create_subscription(self, kind, topic, *args, **kwargs):
            if topic not in V.CONTEXT_TOPICS:
                raise PermissionError('vehicle tap: subscription outside the fixed context allowlist')
            return super().create_subscription(kind, topic, *args, **kwargs)

    return PassiveNode


# ------------------------------------------------------------------------------- tap

def run_tap(vehicle_domain, out):
    if os.environ.get('ROS_DOMAIN_ID', '0') != str(vehicle_domain):
        raise SystemExit(f'tap: ROS_DOMAIN_ID={os.environ.get("ROS_DOMAIN_ID")!r} differs from '
                         f'--vehicle-domain {vehicle_domain}; refusing (the environment is never changed)')
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    rclpy.init(args=[])
    name = f'{V.TAP_PREFIX}{os.getpid()}'   # hidden and unique: no duplicate-name MRM risk
    node = passive_node_class()(name, enable_rosout=False, start_parameter_services=False,
                                use_global_arguments=False, parameter_overrides=[],
                                automatically_declare_parameters_from_overrides=False)
    from rclpy.qos import ReliabilityPolicy, DurabilityPolicy
    lock, wake = threading.Lock(), threading.Event()
    pending, counts, last = {}, [0]*len(V.CONTEXT), [None]*len(V.CONTEXT)
    gate, gate_reader = G.GateTap(), [None]
    loop_time, writer_time = [time.monotonic()], [time.monotonic()]

    def receive(index, data):
        with lock:
            pending[index] = bytes(data)
            counts[index] += 1
            last[index] = time.monotonic()
        wake.set()

    def gate_graph():
        return G.endpoint_trust(node.get_publishers_info_by_topic(G.GATE_TOPIC),
                                ReliabilityPolicy.RELIABLE, DurabilityPolicy.TRANSIENT_LOCAL)

    def receive_gate(generation, data):
        gid_now = gate_graph()[0]            # the graph at receipt must still show this session
        now = time.monotonic()
        with lock:
            if now - loop_time[0] > G.STALL_S:
                gate.stall(now - loop_time[0])   # sample delivered after a stall: not attributable
            gate.receive(generation, data, gid_now)
            counts[GATE_INDEX] += 1
            last[GATE_INDEX] = now
        wake.set()

    def poll_gate():
        now = time.monotonic()
        gap = now - loop_time[0]
        loop_time[0] = now
        writer_gap = now - writer_time[0]
        with lock:
            if gap > G.STALL_S or writer_gap > G.STALL_S:
                gate.stall(max(gap, writer_gap))
                if writer_gap > G.STALL_S:
                    return               # no new session while the pipe writer is blocked
            generation = gate.evaluate(*gate_graph())
        if generation is not None:       # new session: a NEW reader, so nothing queued earlier is taken
            if gate_reader[0] is not None:
                node.destroy_subscription(gate_reader[0])
            gate_reader[0] = node.create_subscription(
                message_type(V.CONTEXT[GATE_INDEX][1]), G.GATE_TOPIC,
                lambda d, g=generation: receive_gate(g, d), qos(True), raw=True)
        wake.set()

    for index, (topic, kind, latched) in enumerate(V.CONTEXT):
        if index != GATE_INDEX:          # the gate reader is created per trusted session
            node.create_subscription(message_type(kind), topic, lambda d, i=index: receive(i, d),
                                     qos(latched), raw=True)
    failure = []

    def check():
        own = (node.get_publisher_names_and_types_by_node(name, '/'),
               node.get_client_names_and_types_by_node(name, '/'),
               node.get_service_names_and_types_by_node(name, '/'))
        error = ''
        if any(own):
            error = f'tap owns vehicle-domain endpoints {own}; stopping'
        others = sorted(n for n, _ in node.get_node_names_and_namespaces()
                        if n.startswith(V.TAP_PREFIX) and n != name)
        if others:
            error = error or 'another vehicle context tap is running: ' + ', '.join(others)
        now = time.monotonic()
        with lock:
            topics = {topic: dict(received=counts[i], age_s=None if last[i] is None else round(now-last[i], 3),
                                  vehicle_publishers=len(node.get_publishers_info_by_topic(topic)))
                      for i, (topic, _, _) in enumerate(V.CONTEXT)}
        return dict(node=name, pid=os.getpid(), vehicle_domain=vehicle_domain,
                    rmw=os.environ.get('RMW_IMPLEMENTATION'), custom_dds_config=bool(os.environ.get('CYCLONEDDS_URI')),
                    localhost_only=os.environ.get('ROS_LOCALHOST_ONLY'), own_endpoints_empty=not any(own),
                    topics=topics, operational_v2x_publishers={t: len(node.get_publishers_info_by_topic(t))
                                                              for t in V.OPERATIONAL_OBSERVATIONS},
                    error=error, wall_time=time.time())

    def writer():
        next_status = 0.
        try:
            while rclpy.ok() and not failure:
                writer_time[0] = time.monotonic()
                wake.wait(.1)
                wake.clear()
                status = check() if time.monotonic() >= next_status else None
                with lock:           # gate events and the gate heartbeat in one consistent order
                    gate_events = gate.drain()
                    heartbeat = gate.state() if status else None
                    batch = sorted(pending.items())
                    pending.clear()
                if status:           # first, so the mirror never judges the tap stale between them
                    status['gate'] = heartbeat
                    out.write(frame(STATUS, 0, json.dumps(status).encode()))
                    next_status = time.monotonic() + STATUS_PERIOD_S
                    if status['error']:
                        failure.append(status['error'])
                for event in gate_events:
                    if event[0] == 'state':
                        out.write(frame(GATE, 0, json.dumps(event[1]).encode()))
                    else:
                        out.write(gate_data_frame(event[1], event[2]))
                for index, payload in batch:
                    out.write(frame(DATA, index, payload))
                if status:           # after the drained events: the heartbeat is the newest state
                    out.write(frame(GATE, 0, json.dumps(heartbeat).encode()))
                out.flush()
        except (BrokenPipeError, OSError, ValueError) as exc:
            failure.append(f'relay pipe failed: {exc}')

    thread = threading.Thread(target=writer, daemon=True)
    thread.start()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    try:
        while rclpy.ok() and thread.is_alive() and not failure:
            try:
                poll_gate()
            except OverflowError as exc:
                failure.append(str(exc))
                break
            executor.spin_once(timeout_sec=.05)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    if failure:
        sys.stderr.write('tap: ' + failure[0] + '\n')
        return 3
    return 0


# ---------------------------------------------------------------------------- mirror

def run_mirror(vehicle_domain, replica_domain, shadow_domain, stream):
    if (os.environ.get('ROS_DOMAIN_ID') != str(replica_domain) or os.environ.get('ROS_LOCALHOST_ONLY') != '1'
            or os.environ.get('CYCLONEDDS_URI')):
        raise SystemExit('mirror: requires the reserved replica domain, ROS_LOCALHOST_ONLY=1 and no '
                         'CYCLONEDDS_URI (set only by the relay supervisor)')
    V.domains(vehicle_domain, replica_domain, shadow_domain)
    import rclpy
    from rclpy.node import Node
    from rclpy.serialization import deserialize_message
    from std_msgs.msg import String
    rclpy.init(args=[])

    class Mirror(passive_node_class()):
        def create_subscription(self, *_a, **_k):
            raise PermissionError('mirror: no subscriptions')

    node = Mirror(V.MIRROR_NODE, enable_rosout=False, start_parameter_services=False,
                  use_global_arguments=False, parameter_overrides=[],
                  automatically_declare_parameters_from_overrides=False)
    types = [message_type(kind) for _, kind, _ in V.CONTEXT]
    # No is_stopped publisher here until the tap reports a trusted gate session (gate_identity.py).
    pubs = [None if i == GATE_INDEX else Node.create_publisher(node, types[i], topic, qos(latched))
            for i, (topic, _, latched) in enumerate(V.CONTEXT)]
    status_pub = Node.create_publisher(node, String, V.RELAY_STATUS, qos(True))
    lock = threading.Lock()
    state = dict(tap=None, tap_receipt=-float('inf'), forwarded=[0]*len(V.CONTEXT), bytes=[0]*len(V.CONTEXT),
                 rejected=[0]*len(V.CONTEXT), last=[None]*len(V.CONTEXT), error='')
    gate = G.GateMirror(create=lambda: Node.create_publisher(node, types[GATE_INDEX], G.GATE_TOPIC, qos(True)),
                        destroy=node.destroy_publisher, publish=lambda pub, payload: pub.publish(payload))

    def type_checked(index, payload):
        try:
            deserialize_message(payload, types[index])   # type check; bytes forwarded unchanged
            return True
        except Exception:  # noqa: BLE001
            with lock:
                state['rejected'][index] += 1
            return False

    def counted(index, payload):
        state['forwarded'][index] += 1
        state['bytes'][index] += len(payload)
        state['last'][index] = time.monotonic()

    def on_status(tap):
        with lock:
            state['tap'], state['tap_receipt'] = tap, time.monotonic()

    def on_gate_state(tap_gate):
        with lock:
            gate.on_state(time.monotonic(), tap_gate)

    def on_gate_data(session, payload):
        if type_checked(GATE_INDEX, payload):
            with lock:
                if gate.on_data(session, payload):
                    counted(GATE_INDEX, payload)

    def on_data(index, payload):
        if type_checked(index, payload):
            pubs[index].publish(payload)
            with lock:
                counted(index, payload)

    def reader():
        try:
            while True:
                dispatch(*read_frame(stream), on_status=on_status, on_gate_state=on_gate_state,
                         on_gate_data=on_gate_data, on_data=on_data)
        except (EOFError, ValueError, OSError) as exc:
            with lock:
                state['error'] = f'relay pipe: {exc}'
                gate.withdraw(state['error'])

    thread = threading.Thread(target=reader, daemon=True)
    thread.start()

    def publish_status():
        now = time.monotonic()
        with lock:
            tap, age = state['tap'], now - state['tap_receipt']
            error = state['error']
            if not error and (tap is None or age > 1.5):
                error = 'vehicle tap status stale'
            if not error and tap.get('vehicle_domain') != vehicle_domain:
                error = 'vehicle tap reports another domain'
            if not error and (tap.get('error') or not tap.get('own_endpoints_empty')):
                error = 'vehicle tap: ' + (tap.get('error') or 'owns endpoints')
            topics = {topic: dict(forwarded=state['forwarded'][i], bytes=state['bytes'][i],
                                  rejected=state['rejected'][i],
                                  age_s=None if state['last'][i] is None else round(now-state['last'][i], 3))
                      for i, (topic, _, _) in enumerate(V.CONTEXT)}
            gate.tick(now, error)        # any relay error, stale tap gate state or stall withdraws
            gate_trust = gate.status()
        # ``ok`` keeps its meaning (relay integrity); gate trust is reported beside it. While the
        # gate state is withdrawn the delivery's replica graph check refuses (fail closed).
        status_pub.publish(String(data=json.dumps(dict(
            ok=not error, error=error, vehicle_domain=vehicle_domain, replica_domain=replica_domain,
            tap=tap, tap_status_age_s=round(age, 3) if age != float('inf') else None, topics=topics,
            gate_trusted=gate_trust['trusted'], gate_trust=gate_trust,
            one_way='vehicle -> replica via OS pipe; no DDS entity in both domains', wall_time=time.time()))))
        return error

    try:
        while rclpy.ok():
            error = publish_status()
            if error.startswith('relay pipe'):
                break
            time.sleep(.2)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    sys.stderr.write('mirror: ' + (state['error'] or 'stopped') + '\n')
    return 4


# ----------------------------------------------------------------------------- probe

PROBE_S = 3.


def test_domain_env(domain):
    """Environment for every replica/shadow-domain child: localhost only, never the vehicle's
    custom DDS configuration (CYCLONEDDS_URI is removed, not inherited)."""
    env = {k: v for k, v in os.environ.items() if k != 'CYCLONEDDS_URI'}
    env.update(ROS_DOMAIN_ID=str(domain), ROS_LOCALHOST_ONLY='1')
    return env


def run_probe(domain, seconds, out):
    """Report the nodes visible in a localhost test domain. Owns no endpoint."""
    if (os.environ.get('ROS_DOMAIN_ID') != str(domain) or os.environ.get('ROS_LOCALHOST_ONLY') != '1'
            or os.environ.get('CYCLONEDDS_URI')):
        raise SystemExit('probe: requires the test domain, ROS_LOCALHOST_ONLY=1 and no CYCLONEDDS_URI')
    import rclpy
    rclpy.init(args=[])
    name = f'_vehicle_test_domain_probe_{os.getpid()}'
    node = passive_node_class()(name, enable_rosout=False, start_parameter_services=False,
                                use_global_arguments=False, parameter_overrides=[],
                                automatically_declare_parameters_from_overrides=False)
    try:
        time.sleep(seconds)   # discovery only; nothing is published or subscribed
        nodes = sorted({n for n, _ in node.get_node_names_and_namespaces()} - {name})
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    out.write(json.dumps(dict(domain=domain, nodes=nodes)) + '\n')
    out.flush()
    return 0


def domain_occupants(domain, seconds=PROBE_S):
    """Nodes already in a test domain, ignoring ros2 CLI/launch observers. Raises on probe failure."""
    result = subprocess.run([sys.executable, '-m', 'vehicle_test_tools.vehicle_context_relay', '--role', 'probe',
                             '--probe-domain', str(domain), '--probe-seconds', str(seconds),
                             '--vehicle-domain', '0', '--replica-domain', '129', '--shadow-domain', '130'],
                            env=test_domain_env(domain), stdin=subprocess.DEVNULL, capture_output=True,
                            timeout=seconds + 30., check=False)
    if result.returncode != 0:
        raise RuntimeError(f'test-domain probe {domain} failed: ' + result.stderr.decode(errors='replace')[-500:])
    nodes = json.loads(result.stdout.decode().strip().splitlines()[-1])['nodes']
    return [n for n in nodes if not V.OBSERVER_NODE.fullmatch(n)]


# ------------------------------------------------------------------------ supervisor

def arguments(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--vehicle-domain', type=int, required=True,
                        help='the operational ROS_DOMAIN_ID; must equal this shell\'s ROS_DOMAIN_ID')
    parser.add_argument('--replica-domain', type=int, default=V.DEFAULT_REPLICA_DOMAIN)
    parser.add_argument('--shadow-domain', type=int, default=191)
    parser.add_argument('--role', choices=('supervisor', 'tap', 'mirror', 'probe'), default='supervisor',
                        help=argparse.SUPPRESS)
    parser.add_argument('--probe-domain', type=int, help=argparse.SUPPRESS)
    parser.add_argument('--probe-seconds', type=float, default=PROBE_S, help=argparse.SUPPRESS)
    options = parser.parse_args(argv)
    if options.role == 'probe':
        if options.probe_domain is None or not 128 <= options.probe_domain <= 232:
            raise ValueError('probe: only reserved test domains [128,232]')
        return options
    V.domains(options.vehicle_domain, options.replica_domain, options.shadow_domain)
    return options


def main(argv=None):
    o = arguments(argv)
    if o.role == 'tap':
        return run_tap(o.vehicle_domain, sys.stdout.buffer)
    if o.role == 'mirror':
        return run_mirror(o.vehicle_domain, o.replica_domain, o.shadow_domain, sys.stdin.buffer)
    if o.role == 'probe':
        return run_probe(o.probe_domain, o.probe_seconds, sys.stdout)
    if os.environ.get('ROS_DOMAIN_ID', '0') != str(o.vehicle_domain):
        raise SystemExit(f'ROS_DOMAIN_ID={os.environ.get("ROS_DOMAIN_ID")!r} differs from --vehicle-domain '
                         f'{o.vehicle_domain}. Run in the vehicle operator\'s unmodified shell.')
    # Startup check: both reserved test domains must be empty (no earlier run, simulator or panel).
    for label, domain in (('replica', o.replica_domain), ('shadow', o.shadow_domain)):
        occupants = domain_occupants(domain)
        if occupants:
            raise SystemExit(f'{label} test domain {domain} is occupied by: {", ".join(occupants)}. '
                             'Stop that run first; nothing was started.')
    base = [sys.executable, '-m', 'vehicle_test_tools.vehicle_context_relay', '--vehicle-domain',
            str(o.vehicle_domain), '--replica-domain', str(o.replica_domain), '--shadow-domain', str(o.shadow_domain)]
    tap_env = dict(os.environ)                       # the vehicle's own settings, unchanged
    mirror_env = test_domain_env(o.replica_domain)   # never inherits the vehicle's CYCLONEDDS_URI
    tap = subprocess.Popen(base + ['--role', 'tap'], env=tap_env, stdin=subprocess.DEVNULL,
                           stdout=subprocess.PIPE, start_new_session=True)
    mirror = subprocess.Popen(base + ['--role', 'mirror'], env=mirror_env, stdin=tap.stdout,
                              stdout=subprocess.DEVNULL, start_new_session=True)
    tap.stdout.close()      # only the mirror holds the read end
    stopping = []
    signal.signal(signal.SIGINT, lambda *_: stopping.append(1))
    signal.signal(signal.SIGTERM, lambda *_: stopping.append(1))
    print(f'[relay] vehicle domain {o.vehicle_domain} (tap pid {tap.pid}, subscribe-only) -> '
          f'replica domain {o.replica_domain} (mirror pid {mirror.pid}, localhost only)', flush=True)
    code = 0
    while not stopping:
        if tap.poll() is not None or mirror.poll() is not None:
            code = 1
            print(f'[relay] FAIL CLOSED: tap exit {tap.poll()}, mirror exit {mirror.poll()}', flush=True)
            break
        time.sleep(.1)
    for child in (tap, mirror):
        if child.poll() is None:
            child.send_signal(signal.SIGINT)
    for child in (tap, mirror):
        try:
            child.wait(timeout=5)
        except subprocess.TimeoutExpired:
            child.kill()
    return code


if __name__ == '__main__':
    sys.exit(main())
