"""H2 S1 stop-only bridge, per-source BENCH prototype. NOT for a vehicle.

  vehicle_test_stop_bridge --source {yield|watchdog} --vehicle-domain <128..232> \\
      --replica-domain <128..232> [--arm <run-id>:<approval-ref>] [--log-file <path.jsonl>]

One instance serves ONE stop source (stop_bridge.SOURCES). Run one instance per source. Each has its
own supervisor (this command, which joins no DDS domain) and two children:

* BRIDGE-V (vehicle domain, the shell's environment): one hidden node with exactly one client, of the
  gate's /control/vehicle_cmd_gate/set_stop. No publisher (rclpy's /parameter_events publisher is an
  inert object), no subscription, no service, no rosout, no parameter services.
* BRIDGE-R (replica domain, localhost, no custom DDS configuration): the source's own service
  stop_bridge.replica_service(key), offered only while ARMED; subscriptions to the S2 relay status and
  to the writer's status (read only); its own latched status topic. No client.

Pipe A carries BRIDGE-R -> BRIDGE-V frames (ARM, HEARTBEAT, DISARM, REQUEST), pipe B the other way
(VSTATUS, ANSWER). No DDS entity is in two domains. If either child exits, the supervisor stops the other
and exits 1 (fail closed). Nothing is sent to the gate when any part stops or fails: no automatic
release, ever.

The prototype refuses operational vehicle domains (anything outside [128,232], so domain 5), a missing
ROS_LOCALHOST_ONLY=1 and any custom DDS configuration. See stop_bridge.py for the rules.
"""
import argparse
import json
import os
import queue
import signal
import subprocess
import sys
import threading
import time

from . import stop_bridge as B
from . import vehicle_shadow as V


def _stdout_frames():
    """The frame pipe is the process's fd 1; anything else printed goes to stderr."""
    out = os.fdopen(os.dup(1), 'wb', buffering=0)
    os.dup2(2, 1)
    sys.stdout = sys.stderr
    os.set_blocking(out.fileno(), False)
    return out


def _send(out, kind, payload, pipe):
    """Non-blocking atomic write (frames <= PIPE_BUF). False if the reader is not keeping up."""
    data = B.encode(kind, payload, pipe)
    try:
        return os.write(out.fileno(), data) == len(data)
    except BlockingIOError:
        return False


def _reader(stream, pipe, frames, errors):
    try:
        while True:
            frames.put(B.read_frame(stream, pipe))
    except (EOFError, B.ProtocolError, OSError, ValueError) as exc:
        errors.append(f'{type(exc).__name__}: {exc}')
        frames.put(None)


def _log(log, record):
    if log is not None:
        log.write(json.dumps(record, default=str) + '\n')
        log.flush()


def _endpoints(node, topic, kind):
    get = node.get_publishers_info_by_topic if kind == 'pub' else node.get_subscriptions_info_by_topic
    return get(topic, no_mangle=True)


# --------------------------------------------------------------------------------- BRIDGE-V

def run_vehicle(source, vehicle_domain, replica_domain, stream_in, log_path):
    error = B.bench_environment_error(os.environ)
    if error or os.environ.get('ROS_DOMAIN_ID') != str(vehicle_domain):
        raise SystemExit('BRIDGE-V: ' + (error or 'ROS_DOMAIN_ID differs from --vehicle-domain'))
    B.bench_domains(vehicle_domain, replica_domain)
    out = _stdout_frames()
    import rclpy
    from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
    from rclpy.node import Node
    from tier4_control_msgs.srv import SetStop

    class Inert:
        def publish(self, _msg):
            pass

        def destroy(self):
            pass

    class VehicleNode(Node):
        """Exactly one client, of the gate's set_stop. Nothing else."""
        clients_made = 0

        def create_publisher(self, *_a, **_k):
            return Inert()   # replaces rclpy's internal /parameter_events publisher

        def create_subscription(self, *_a, **_k):
            raise PermissionError('BRIDGE-V: subscriptions are forbidden')

        def create_service(self, *_a, **_k):
            raise PermissionError('BRIDGE-V: services are forbidden')

        def create_client(self, srv_type, name, *a, **k):
            if self.clients_made or srv_type is not SetStop or name != B.GATE_SERVICE:
                raise PermissionError('BRIDGE-V: only one client, of ' + B.GATE_SERVICE)
            self.clients_made += 1
            return super().create_client(srv_type, name, *a, **k)

    rclpy.init(args=[])
    name = f'{B.vehicle_node_prefix(source)}{os.getpid()}'
    node = VehicleNode(name, enable_rosout=False, start_parameter_services=False, use_global_arguments=False,
                       parameter_overrides=[], automatically_declare_parameters_from_overrides=False)
    client = node.create_client(SetStop, B.GATE_SERVICE)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    half = B.VehicleHalf(source)
    log = open(log_path, 'a', encoding='utf-8') if log_path else None
    frames, errors = queue.Queue(), []
    threading.Thread(target=_reader, args=(stream_in, B.PIPE_A, frames, errors), daemon=True).start()
    calls = {}              # id -> dict(t, future, stop)
    late = set()
    gate = dict(server=None, reason='not checked', detail=[], others=[], own='not checked')
    gap_max = [0.]
    rq, rr = B.request_topic(B.GATE_SERVICE), B.reply_topic(B.GATE_SERVICE)

    def server_now():
        pin, reason = B.server_identity(_endpoints(node, rq, 'sub'), _endpoints(node, rr, 'pub'), *B.GATE_NODE)
        gate['server'], gate['reason'] = pin, reason
        return pin

    def graph():
        server_now()
        gate['detail'] = B.describe(_endpoints(node, rq, 'sub'))[:4]
        names = [n for n, _ in node.get_node_names_and_namespaces()]
        gate['others'] = sorted(n for n in names if n.startswith(B.vehicle_node_prefix(source)) and n != name)
        ns = node.get_namespace()
        pubs = node.get_publisher_names_and_types_by_node(name, ns)
        subs = node.get_subscriber_names_and_types_by_node(name, ns)
        srvs = node.get_service_names_and_types_by_node(name, ns)
        clis = [c for c, _ in node.get_client_names_and_types_by_node(name, ns)]
        gate['own'] = ('one gate client only' if not pubs and not subs and not srvs and clis == [B.GATE_SERVICE]
                       else dict(publishers=[p for p, _ in pubs], subscriptions=[s for s, _ in subs],
                                 services=[s for s, _ in srvs], clients=clis))

    def answer(rid, outcome, success, message, call_s):
        if not _send(out, B.ANSWER, dict(id=rid, outcome=outcome, success=success, message=message,
                                         call_s=call_s), B.PIPE_B):
            half.latch('pipe B blocked: BRIDGE-R is not reading')

    def done(rid, future):
        entry = calls.pop(rid, None)
        now = time.monotonic()
        if entry is None:
            if rid in late:
                late.discard(rid)
                half.counts['late_answers'] += 1
                _log(log, dict(t=time.time(), event='late_gate_answer', id=rid))
            return
        try:
            result = future.result()
            success, message = result.status.success, result.status.message
            if type(success) is not bool:
                raise ValueError('gate answer without a boolean success')
        except Exception as exc:  # noqa: BLE001 - outcome unknown: no answer is forwarded
            half.counts['no_answer'] += 1
            _log(log, dict(t=time.time(), event='gate_call_failed', id=rid, error=str(exc)))
            answer(rid, 'no_answer', None, str(exc)[:200], round(now - entry['t'], 4))
            return
        _log(log, dict(t=time.time(), event='gate_answer', id=rid, stop=entry['stop'], success=success,
                       call_s=round(now - entry['t'], 4)))
        answer(rid, 'answered', success, message, round(now - entry['t'], 4))

    def on_request(now, frame):
        rid = frame['id']
        if type(rid) is not int or rid in calls:
            raise B.ProtocolError(f'request id {rid!r} repeated or malformed')
        reason = half.decide(now, frame, server_now(), client.service_is_ready())
        if reason:
            _log(log, dict(t=time.time(), event='not_sent', id=rid, stop=frame['stop'], reason=reason))
            answer(rid, 'not_sent', False, reason, None)
            return
        request = SetStop.Request()
        request.stop, request.request_source = frame['stop'], B.SOURCES[source].request_source
        _log(log, dict(t=time.time(), event='gate_call', id=rid, stop=frame['stop'],
                       request_source=request.request_source, age_s=round(now - frame['t_r'], 4)))
        try:
            future = client.call_async(request)
        except Exception as exc:  # noqa: BLE001 - outcome unknown
            half.counts['no_answer'] += 1
            answer(rid, 'no_answer', None, str(exc)[:200], None)
            return
        calls[rid] = dict(t=now, future=future, stop=frame['stop'])
        future.add_done_callback(lambda f, rid=rid: done(rid, f))

    code = 0
    last_loop = last_check = last_status = time.monotonic()
    try:
        graph()
        while rclpy.ok():
            executor.spin_once(timeout_sec=B.LOOP_S)
            now = time.monotonic()
            gap = now - last_loop
            last_loop = now
            gap_max[0] = max(gap_max[0], gap)
            if gap > B.STALL_S:
                # Before any queued frame: a request that waited in pipe A while this half was frozen is
                # then refused (the bridge is no longer armed).
                half.tick(now, gate['server'], gap)
            while True:
                try:
                    item = frames.get_nowait()
                except queue.Empty:
                    break
                if item is None:
                    raise B.ProtocolError('pipe A: ' + (errors[-1] if errors else 'closed'))
                kind, frame = item
                now = time.monotonic()
                if kind == B.ARM:
                    half.on_arm(now, frame, server_now())
                    _log(log, dict(t=time.time(), event='arm', epoch=frame['epoch'], state=half.state, fault=half.fault))
                elif kind == B.HEARTBEAT:
                    half.on_heartbeat(now, frame)
                elif kind == B.DISARM:
                    half.on_disarm(frame)
                    _log(log, dict(t=time.time(), event='disarm', reason=frame['reason']))
                else:
                    on_request(now, frame)
            for rid, entry in list(calls.items()):
                if now - entry['t'] > B.V_CALL_TIMEOUT_S:
                    calls.pop(rid)
                    late.add(rid)
                    half.counts['no_answer'] += 1
                    _log(log, dict(t=time.time(), event='no_answer', id=rid, stop=entry['stop']))
                    answer(rid, 'no_answer', None, f'no gate answer within {B.V_CALL_TIMEOUT_S:g} s', None)
            if now - last_check >= B.CHECK_PERIOD_S:
                last_check = now
                graph()
                half.tick(now, gate['server'], gap)
            if now - last_status >= B.VSTATUS_PERIOD_S:
                last_status = now
                if not _send(out, B.VSTATUS, dict(
                        source=source, state=half.state, epoch=half.epoch, fault=half.fault, gate_server=gate['server'],
                        gate_reason=gate['reason'], gate_detail=gate['detail'], others=gate['others'],
                        calls=half.counts['calls'], not_sent=half.counts['not_sent'],
                        no_answer=half.counts['no_answer'], late_answers=half.counts['late_answers'],
                        loop_gap_max_s=round(gap_max[0], 3), own_endpoints=gate['own'], t=now), B.PIPE_B):
                    half.latch('pipe B blocked: BRIDGE-R is not reading')
    except B.ProtocolError as exc:
        sys.stderr.write(f'BRIDGE-V: {exc}\n')
        code = 4
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # No release, no request of any kind on the way out.
        node.destroy_node()
        rclpy.try_shutdown()
    return code


# --------------------------------------------------------------------------------- BRIDGE-R

def run_replica(source, vehicle_domain, replica_domain, arm, stream_in, log_path):
    error = B.bench_environment_error(os.environ)
    if error or os.environ.get('ROS_DOMAIN_ID') != str(replica_domain):
        raise SystemExit('BRIDGE-R: ' + (error or 'ROS_DOMAIN_ID differs from --replica-domain'))
    B.bench_domains(vehicle_domain, replica_domain)
    out = _stdout_frames()
    import rclpy
    from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
    from rclpy.impl.implementation_singleton import rclpy_implementation as _rclpy
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_services_default
    from std_msgs.msg import String
    from rclpy.type_support import check_is_valid_srv_type
    from tier4_control_msgs.srv import SetStop
    check_is_valid_srv_type(SetStop)    # loads the C type support (the server is created on arming)

    class ReplicaNode(Node):
        def create_client(self, *_a, **_k):
            raise PermissionError('BRIDGE-R: service clients are forbidden')

    s = B.SOURCES[source]
    rclpy.init(args=[])
    name = B.replica_node(source)
    node = ReplicaNode(name, enable_rosout=False, start_parameter_services=False, use_global_arguments=False,
                       parameter_overrides=[], automatically_declare_parameters_from_overrides=False)
    latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    seen = dict(relay=(None, None), writer=(None, None))

    def keep(key):
        def callback(msg):
            try:
                seen[key] = (json.loads(msg.data), time.monotonic())
            except ValueError:
                seen[key] = (None, time.monotonic())
        return callback

    node.create_subscription(String, V.RELAY_STATUS, keep('relay'), latched)
    node.create_subscription(String, s.writer_status, keep('writer'), latched)
    status_pub = node.create_publisher(String, B.status_topic(source), latched)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    service_name = B.replica_service(source)
    rq, rr = B.request_topic(service_name), B.reply_topic(service_name)
    arming = B.Arming(source)
    ledger = B.Ledger(source)
    log = open(log_path, 'a', encoding='utf-8') if log_path else None
    frames, errors = queue.Queue(), []
    threading.Thread(target=_reader, args=(stream_in, B.PIPE_B, frames, errors), daemon=True).start()
    vstat = dict(status=None, t=None)
    srv = dict(impl=None)
    health = dict(pipe_a='', gap_max=0., stalls=0, armed_at=float('inf'))
    arm_error = B.arm_reference_error(arm)
    run_id = arm.split(':', 1)[0] if not arm_error else None

    def age(t, now):
        return None if t is None else now - t

    def identity():
        return B.client_identity(source, _endpoints(node, rq, 'pub'), _endpoints(node, rr, 'sub'),
                                 node.get_publishers_info_by_topic(s.writer_status))

    def own_server():
        readers, writers = _endpoints(node, rq, 'sub'), _endpoints(node, rr, 'pub')
        if srv['impl'] is None:
            return ('' if not readers and not writers else
                    f'another server of {service_name} exists: ' + json.dumps(B.describe(readers))[:160]), None
        pin, reason = B.server_identity(readers, writers, name, '/')
        own = [e for e in node.get_publishers_info_by_topic(B.status_topic(source)) if e.node_name == name]
        if pin is None:
            return 'bridge service server not exactly this bridge: ' + reason, None
        if len(own) != 1:
            return f'{len(own)} bridge status publishers named {name} (a second instance of this source?)', None
        if pin['participant'] != B.participant(bytes(own[0].endpoint_gid)):
            return 'the bridge service server is in another DDS participant than this bridge', None
        return '', pin

    def conditions(now):
        relay, relay_t = seen['relay']
        writer, writer_t = seen['writer']
        c = {'A1_authorization': arm_error, 'A2_isolation': ''}
        c['A3_vehicle_gate'] = B.vehicle_half_error(source, vstat['status'], age(vstat['t'], now))
        c['A4_relay_gate_trust'] = B.relay_error(relay, age(relay_t, now), vehicle_domain, replica_domain)
        c['A5_writer'] = B.writer_status_error(source, writer, age(writer_t, now))
        pin, why = identity()
        server_error, server_pin = own_server()
        c['A6_identity'] = why or server_error
        names = [n for n, _ in node.get_node_names_and_namespaces()]
        statuses = node.get_publishers_info_by_topic(B.status_topic(source))
        c['A7_uniqueness'] = ('' if names.count(name) == 1 and len(statuses) == 1 else
                              f'{names.count(name)} nodes named {name}, {len(statuses)} status publishers')
        c['health'] = health['pipe_a'] or ('' if not errors else 'pipe B: ' + errors[-1])
        v = vstat['status'] or {}
        if arming.armed and isinstance(v.get('t'), (int, float)) and v['t'] > health['armed_at'] + B.ARM_ACK_S \
                and v.get('state') != 'ARMED':
            # A status BRIDGE-V composed after it must have processed ARM (same host monotonic clock).
            c['A3_vehicle_gate'] = c['A3_vehicle_gate'] or f'BRIDGE-V state {v.get("state")} after ARM'
        pins = dict(client=json.dumps(pin, sort_keys=True),
                    gate_server=json.dumps((vstat['status'] or {}).get('gate_server'), sort_keys=True),
                    relay=json.dumps(B.relay_pin(relay) if not c['A4_relay_gate_trust'] else None, sort_keys=True))
        if arming.armed:
            pins['server'] = json.dumps(server_pin, sort_keys=True)
        return c, pins

    def send_a(kind, payload):
        if not _send(out, kind, payload, B.PIPE_A):
            health['pipe_a'] = 'pipe A blocked: BRIDGE-V is not reading'
            return False
        return True

    def respond(header, success, message):
        if srv['impl'] is None or header is None:
            return False
        response = SetStop.Response()
        response.status.success, response.status.message = success, message
        try:
            with node.handle:
                srv['impl'].service_send_response(response, header.request_id)
            return True
        except Exception as exc:  # noqa: BLE001 - the writer's deadline handles a lost answer
            _log(log, dict(t=time.time(), event='response_failed', error=str(exc)))
            return False

    def fault(now, reason):
        if arming.latch(now, reason) or srv['impl'] is not None:
            disarm(now)

    def disarm(now):
        # No release, no clearing: the service disappears and BRIDGE-V refuses everything from now on.
        if srv['impl'] is not None:
            try:
                srv['impl'].destroy_when_not_in_use()
            except Exception:  # noqa: BLE001
                pass
            srv['impl'] = None
        send_a(B.DISARM, dict(epoch=arming.epoch, reason=arming.fault))
        _log(log, dict(t=time.time(), event='disarmed', fault=arming.fault))
        sys.stderr.write(f'BRIDGE-R {source}: DISARMED-FAULT: {arming.fault}\n')

    def arm_now(now, pins):
        gate_server = (vstat['status'] or {}).get('gate_server')
        if not send_a(B.ARM, dict(epoch=arming.epoch, source=source, run=run_id, gate_server=gate_server)):
            fault(now, 'could not send ARM to BRIDGE-V')
            return
        health['armed_at'] = now
        with node.handle:
            srv['impl'] = _rclpy.Service(node.handle, SetStop, service_name,
                                         qos_profile_services_default.get_c_qos_profile())
        _log(log, dict(t=time.time(), event='armed', epoch=arming.epoch, pins=pins))
        sys.stderr.write(f'BRIDGE-R {source}: ARMED (epoch {arming.epoch}, run {run_id})\n')

    def on_request(now, request, header):
        stop, request_source = request.stop, request.request_source
        wall_age = time.time() - header.source_timestamp / 1e9 if header.source_timestamp else None
        pin, why = identity()
        if why or json.dumps(pin, sort_keys=True) != arming.pins['client']:
            text = ledger.refuse(now, stop, request_source, 'refused_identity', 'caller identity: ' + (why or 'changed'))
            respond(header, False, text)
            fault(now, 'caller identity check failed at request: ' + (why or 'pinned client changed'))
            return
        if wall_age is None or wall_age > B.REQUEST_MAX_AGE_S:
            text = ledger.refuse(now, stop, request_source, 'refused_age',
                                 'request delayed ' + ('(no source timestamp)' if wall_age is None else f'{wall_age:.3f} s'))
            respond(header, False, text)
            fault(now, text)
            return
        rid, refusal = ledger.admit(now, stop, request_source)
        if rid is None:
            counter, reason = refusal
            text = ledger.refuse(now, stop, request_source, counter, reason)
            respond(header, False, text)
            fault(now, text)
            return
        ledger.track(rid, now, stop, header)
        _log(log, dict(t=time.time(), event='forward', id=rid, stop=stop, age_s=round(wall_age, 4)))
        if not send_a(B.REQUEST, dict(id=rid, epoch=arming.epoch, stop=stop, request_source=request_source, t_r=now)):
            fault(now, 'pipe A blocked with a request (outcome: not sent)')

    def publish_status(now):
        relay, relay_t = seen['relay']
        status_pub.publish(String(data=json.dumps(dict(
            source=source, request_source=s.request_source, service=service_name, state=arming.state,
            armed=arming.armed, epoch=arming.epoch, latched_fault=arming.fault or None,
            arm_conditions={k: dict(ok=v[0], detail=v[1]) for k, v in arming.conditions.items()},
            pins=arming.pins, run=run_id, ledger=ledger.status(), vehicle_half=vstat['status'],
            vehicle_half_age_s=None if vstat['t'] is None else round(now - vstat['t'], 3),
            relay_age_s=None if relay_t is None else round(now - relay_t, 3),
            loop_gap_max_s=round(health['gap_max'], 3), bench_only=True, wall_time=time.time()), default=str)))

    code = 0
    last_loop = last_check = last_beat = last_status = time.monotonic()
    try:
        while rclpy.ok():
            executor.spin_once(timeout_sec=B.LOOP_S)
            now = time.monotonic()
            gap = now - last_loop
            last_loop = now
            health['gap_max'] = max(health['gap_max'], gap)
            if gap > B.STALL_S:
                health['stalls'] += 1
                fault(now, f'BRIDGE-R loop stalled for {gap:.2f} s')
            while True:
                try:
                    item = frames.get_nowait()
                except queue.Empty:
                    break
                if item is None:
                    raise B.ProtocolError('pipe B: ' + (errors[-1] if errors else 'closed'))
                kind, frame = item
                if kind == B.VSTATUS:
                    # Freshness from BRIDGE-V's send time (same host, monotonic), not from the receipt.
                    sent = frame['t'] if isinstance(frame['t'], (int, float)) else -float('inf')
                    vstat['status'], vstat['t'] = frame, min(sent, time.monotonic())
                    continue
                header, response, record = ledger.answer(time.monotonic(), frame)
                if response is not None:
                    record['responded'] = respond(header, *response)
                elif record['outcome'] == 'no_answer':
                    fault(time.monotonic(), f'gate outcome uncertain for request {record["id"]} (no answer)')
                _log(log, dict(record, t_record=record.get('t'), t=time.time(), event='answer'))
            now = time.monotonic()
            for rid in ledger.expire(now):
                _log(log, dict(t=time.time(), event='expired', id=rid))
                fault(now, f'no answer frame for request {rid} within {B.R_ANSWER_WAIT_S:g} s (outcome uncertain)')
            if srv['impl'] is not None:
                while srv['impl'] is not None:
                    with node.handle:
                        taken = srv['impl'].service_take_request(SetStop.Request)
                    if not taken or taken[0] is None:   # Humble returns (None, None) when nothing is queued
                        break
                    on_request(time.monotonic(), *taken)
            if now - last_check >= B.CHECK_PERIOD_S:
                last_check = now
                c, pins = conditions(now)
                action = arming.evaluate(now, c, pins)
                if action == 'arm':
                    arm_now(now, pins)
                elif action == 'fault':
                    disarm(now)
            if arming.armed and now - last_beat >= B.HEARTBEAT_PERIOD_S:
                last_beat = now
                send_a(B.HEARTBEAT, dict(epoch=arming.epoch, t=now))
            if now - last_status >= B.STATUS_PERIOD_S:
                last_status = now
                publish_status(now)
    except B.ProtocolError as exc:
        sys.stderr.write(f'BRIDGE-R: {exc}\n')
        code = 4
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return code


# --------------------------------------------------------------------------------- supervisor

def arguments(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--source', choices=sorted(B.SOURCES), required=True)
    parser.add_argument('--vehicle-domain', type=int, required=True)
    parser.add_argument('--replica-domain', type=int, required=True)
    parser.add_argument('--arm', default=None, help='<run-id>:<approval-ref>; without it the bridge never arms')
    parser.add_argument('--log-file', default='', help='JSON-lines request log (BRIDGE-V adds .vehicle.jsonl)')
    parser.add_argument('--role', choices=('supervisor', 'vehicle', 'replica'), default='supervisor',
                        help=argparse.SUPPRESS)
    options = parser.parse_args(argv)
    try:
        B.bench_domains(options.vehicle_domain, options.replica_domain)
    except ValueError as exc:
        raise SystemExit(f'{exc}. Nothing was started.') from None
    return options


def main(argv=None):
    o = arguments(argv)
    vehicle_log = (o.log_file + '.vehicle.jsonl') if o.log_file else ''
    if o.role in ('vehicle', 'replica'):
        if o.role == 'vehicle':
            code = run_vehicle(o.source, o.vehicle_domain, o.replica_domain, sys.stdin.buffer, vehicle_log)
        else:
            code = run_replica(o.source, o.vehicle_domain, o.replica_domain, o.arm, sys.stdin.buffer, o.log_file)
        sys.stderr.flush()
        os._exit(code)      # the pipe reader thread may still block in read(); nothing else is left to do
    error = B.bench_environment_error(os.environ)
    if error:
        raise SystemExit(error + '. Nothing was started.')
    if os.environ.get('ROS_DOMAIN_ID') != str(o.vehicle_domain):
        raise SystemExit(f'ROS_DOMAIN_ID={os.environ.get("ROS_DOMAIN_ID")!r} differs from --vehicle-domain '
                         f'{o.vehicle_domain}. Nothing was started.')
    base = [sys.executable, '-m', 'vehicle_test_tools.vehicle_stop_bridge', '--source', o.source,
            '--vehicle-domain', str(o.vehicle_domain), '--replica-domain', str(o.replica_domain),
            '--log-file', o.log_file]
    a_read, a_write = os.pipe()      # BRIDGE-R -> BRIDGE-V
    b_read, b_write = os.pipe()      # BRIDGE-V -> BRIDGE-R
    vehicle = subprocess.Popen(base + ['--role', 'vehicle'], env=dict(os.environ), stdin=a_read, stdout=b_write,
                               start_new_session=True)
    replica = subprocess.Popen(base + ['--role', 'replica'] + (['--arm', o.arm] if o.arm is not None else []),
                               env={**{k: v for k, v in os.environ.items() if k != 'CYCLONEDDS_URI'},
                                    'ROS_DOMAIN_ID': str(o.replica_domain), 'ROS_LOCALHOST_ONLY': '1'},
                               stdin=b_read, stdout=a_write, start_new_session=True)
    for fd in (a_read, a_write, b_read, b_write):
        os.close(fd)
    stopping = []
    signal.signal(signal.SIGINT, lambda *_: stopping.append(1))
    signal.signal(signal.SIGTERM, lambda *_: stopping.append(1))
    print(f'[stop-bridge {o.source}] BENCH PROTOTYPE: BRIDGE-V pid {vehicle.pid} (vehicle domain {o.vehicle_domain}, '
          f'one client of {B.GATE_SERVICE}) <-> BRIDGE-R pid {replica.pid} (replica domain {o.replica_domain}, '
          f'{B.replica_service(o.source)}); {"arming requested" if o.arm else "never arms (no --arm)"}', flush=True)
    code = 0
    while not stopping:
        if vehicle.poll() is not None or replica.poll() is not None:
            code = 1
            print(f'[stop-bridge {o.source}] FAIL CLOSED: BRIDGE-V exit {vehicle.poll()}, BRIDGE-R exit '
                  f'{replica.poll()}; nothing was sent to the gate on the way out', flush=True)
            break
        time.sleep(.05)
    for child in (vehicle, replica):
        if child.poll() is None:
            child.send_signal(signal.SIGINT)
    for child in (vehicle, replica):
        try:
            child.wait(timeout=5)
        except subprocess.TimeoutExpired:
            child.kill()
            child.wait()
    return code


if __name__ == '__main__':
    sys.exit(main())
