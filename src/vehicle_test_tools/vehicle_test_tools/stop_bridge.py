"""H2 S1 stop-only bridge: per-source BENCH prototype (2026-12-18). Pure logic, no ROS imports.

Provisional architecture for bench evaluation (S1_STOP_BRIDGE_DESIGN.md, option B). It is NOT
approved for a vehicle: the prototype refuses every vehicle domain outside the reserved test range
[128, 232] (so operational domain 5 is refused), any non-localhost DDS setting and any custom DDS
configuration file.

One bridge instance serves exactly ONE stop source (``SOURCES``). There are two instances, the
coordinator's and the watchdog supervisor's, with separate processes, pipes and supervisors:

* BRIDGE-R (replica domain) offers its source's own service ``replica_service(key)``. The writer is
  pointed at it with its existing service-name parameter (coordinator ``stop_service``, supervisor
  ``watchdog.stop_service``); the writers' code is unchanged.
* BRIDGE-V (vehicle domain) holds one client of the gate's ``/control/vehicle_cmd_gate/set_stop``.

Caller identity (Humble rclpy exposes no request writer GUID: only a sequence number and the
source timestamp) is established from the replica graph, never from the request alone:

* the bridge's service has exactly one client: one request writer and one reply reader, both of
  the writer node expected for this source;
* both client endpoints are in the same DDS participant as the single publisher of that writer's
  status topic, whose content must show the stop-only HIL authority (arming condition A5);
* those endpoints are pinned at arming; any change of them, any second client and any second
  server latch DISARMED-FAULT. The graph is checked every loop and again for every request;
* the request's ``request_source`` must ALSO equal this bridge's single source exactly. BRIDGE-V
  checks the source again on its own before calling the gate.

A bridge therefore can never set or clear another source's flag. It never originates a request,
never sends anything when it stops or fails (no automatic release), never invents an answer and
never answers when the outcome is uncertain (the writer's own 1 s deadline then latches its fault).
"""
import json
import math
import re
import struct
from collections import deque
from dataclasses import dataclass

ROOT = '/v2x_vehicle_test/stop_bridge'
GATE_SERVICE = '/control/vehicle_cmd_gate/set_stop'
GATE_NODE = ('vehicle_cmd_gate', '/control')
REQUEST_TYPE = 'tier4_control_msgs::srv::dds_::SetStop_Request_'   # DDS names (no_mangle graph query)
REPLY_TYPE = 'tier4_control_msgs::srv::dds_::SetStop_Response_'
HIL_PROFILE = 'hil_stop_only'


@dataclass(frozen=True)
class Source:
    key: str
    request_source: str        # the gate's per-source flag name: the only one this bridge may touch
    writer_node: str           # the replica node that must own the client (and the status publisher)
    writer_status: str         # that node's latched JSON status topic (arming condition A5)


# Fixed in code, never a parameter.
SOURCES = {
    'yield': Source('yield', 'cuip_v2x_emergency_yield', 'emergency_yield', '/v2x/emergency_yield/status'),
    'watchdog': Source('watchdog', 'cuip_v2x_emergency_yield_watchdog', 'emergency_yield_supervisor',
                       '/v2x/emergency_yield/supervisor/status'),
}


def replica_service(key):
    return f'{ROOT}/{key}/set_stop'


def status_topic(key):
    return f'{ROOT}/{key}/status'


def replica_node(key):
    return f'vehicle_test_stop_bridge_{key}'


def vehicle_node_prefix(key):
    return f'_vehicle_test_stop_bridge_{key}_'


def request_topic(service):
    return 'rq' + service + 'Request'


def reply_topic(service):
    return 'rr' + service + 'Reply'


# ------------------------------------------------------------------------- bounds and deadlines
MAX_IN_FLIGHT = 2              # per bridge (= per source); F5 max_unanswered
MAX_RATE = 4                   # requests per RATE_WINDOW_S per bridge
RATE_WINDOW_S = 1.0
REQUEST_MAX_AGE_S = .25        # writer send -> BRIDGE-R take, and BRIDGE-R take -> BRIDGE-V call
V_CALL_TIMEOUT_S = 5.0         # BRIDGE-V: no gate answer within this -> no_answer (uncertain)
R_ANSWER_WAIT_S = 6.0          # BRIDGE-R: no answer frame within this -> uncertain (silent)
LOOP_S = .005                  # BRIDGE-R and BRIDGE-V loop period
CHECK_PERIOD_S = .05           # arming conditions and graph checks
HEARTBEAT_PERIOD_S = .1        # R -> V while armed
HEARTBEAT_STALE_S = .5         # V latches a fault without an R heartbeat for this long while armed
VSTATUS_PERIOD_S = .1          # V -> R
VSTATUS_STALE_S = .5           # R latches a fault without V status for this long while armed
RELAY_STALE_S = 1.0
WRITER_STALE_S = 1.5           # the supervisor republishes its status at least every 1 s
STALL_S = 1.0                  # a gap in either loop above this latches a fault
ARM_ACK_S = .1                 # BRIDGE-V status composed this long after ARM must report ARMED
STATUS_PERIOD_S = .25
RECENT = 10
NOT_SENT = 'stop bridge: not sent: '
ARM_REF = re.compile(r'[A-Za-z0-9][A-Za-z0-9._-]{0,63}:[A-Za-z0-9][A-Za-z0-9._/-]{0,63}')


# ------------------------------------------------------------------------- isolation (bench only)
def bench_domains(vehicle, replica):
    """The prototype runs only between two reserved localhost test domains."""
    for name, value in (('vehicle', vehicle), ('replica', replica)):
        if type(value) is not int or not 128 <= value <= 232:
            raise ValueError(f'stop bridge prototype: the {name} domain must be a reserved test domain in '
                             f'[128,232] (got {value!r}); operational vehicle domains such as 5 are refused')
    if vehicle == replica:
        raise ValueError('stop bridge prototype: vehicle and replica domains must differ')
    return vehicle, replica


def bench_environment_error(env):
    if env.get('ROS_LOCALHOST_ONLY') != '1':
        return 'stop bridge prototype: ROS_LOCALHOST_ONLY=1 is required (bench only)'
    for key in ('CYCLONEDDS_URI', 'FASTRTPS_DEFAULT_PROFILES_FILE', 'ROS_DISCOVERY_SERVER'):
        if env.get(key):
            return f'stop bridge prototype: {key} is set; custom or vehicle DDS configurations are refused'
    return ''


def arm_reference_error(text):
    if text is None:
        return 'not authorized: started without --arm <run-id>:<approval-ref> (stays disarmed)'
    if not isinstance(text, str) or not ARM_REF.fullmatch(text):
        return 'malformed --arm value (expected <run-id>:<approval-ref>)'
    return ''


# ------------------------------------------------------------------------- pipe frames
MAGIC = b'EYB1'
HEADER = struct.Struct('>4sBI')
MAX_FRAME = 4000            # header + body <= PIPE_BUF: a non-blocking pipe write is atomic
# Pipe A (BRIDGE-R -> BRIDGE-V) and pipe B (BRIDGE-V -> BRIDGE-R).
ARM, HEARTBEAT, DISARM, REQUEST = 1, 2, 3, 4
VSTATUS, ANSWER = 10, 11
PIPE_A = (ARM, HEARTBEAT, DISARM, REQUEST)
PIPE_B = (VSTATUS, ANSWER)
KEYS = {
    ARM: {'epoch', 'source', 'run', 'gate_server'},
    HEARTBEAT: {'epoch', 't'},
    DISARM: {'epoch', 'reason'},
    REQUEST: {'id', 'epoch', 'stop', 'request_source', 't_r'},
    VSTATUS: {'source', 'state', 'epoch', 'fault', 'gate_server', 'gate_reason', 'gate_detail', 'others',
              'calls', 'not_sent', 'no_answer', 'late_answers', 'loop_gap_max_s', 'own_endpoints', 't'},
    ANSWER: {'id', 'outcome', 'success', 'message', 'call_s'},
}
OUTCOMES = ('answered', 'not_sent', 'no_answer')


class ProtocolError(ValueError):
    """A corrupt or unexpected frame: the receiving half exits and the bridge fails closed."""


def encode(kind, payload, pipe):
    if kind not in pipe or set(payload) != KEYS[kind]:
        raise ProtocolError(f'frame kind {kind} with keys {sorted(payload)} not allowed on this pipe')
    body = json.dumps(payload, allow_nan=False, separators=(',', ':')).encode()
    if len(body) > MAX_FRAME:
        raise ProtocolError('frame too large')
    return HEADER.pack(MAGIC, kind, len(body)) + body


def read_frame(stream, pipe):
    head = stream.read(HEADER.size)
    if len(head) != HEADER.size:
        raise EOFError('bridge pipe closed')
    magic, kind, size = HEADER.unpack(head)
    if magic != MAGIC or kind not in pipe or size > MAX_FRAME:
        raise ProtocolError('corrupt bridge frame')
    body = stream.read(size)
    if len(body) != size:
        raise EOFError('bridge pipe closed mid-frame')
    try:
        payload = json.loads(body)
    except ValueError as exc:
        raise ProtocolError('bridge frame is not JSON') from exc
    if not isinstance(payload, dict) or set(payload) != KEYS[kind]:
        raise ProtocolError(f'bridge frame kind {kind} has unexpected keys')
    return kind, payload


# ------------------------------------------------------------------------- graph identity
def _gid(e):
    return bytes(e.endpoint_gid)


def participant(gid):
    """GUID prefix (participant) of an endpoint GID: its first 12 bytes."""
    return bytes(gid)[:12].hex()


def describe(endpoints):
    return [dict(node=e.node_name, namespace=e.node_namespace, type=e.topic_type, gid=_gid(e).hex())
            for e in endpoints]


def client_identity(source, request_writers, reply_readers, status_publishers):
    """(pin | None, reason): the single client of this bridge's replica service, bound to the writer
    node's status publisher (same DDS participant).

    ``request_writers``: publishers of the service request topic (one per client);
    ``reply_readers``: subscriptions of the reply topic (one per client);
    ``status_publishers``: publishers of the writer's status topic."""
    s = SOURCES[source]
    if len(request_writers) != 1 or len(reply_readers) != 1:
        return None, (f'{len(request_writers)} client request writer(s) and {len(reply_readers)} reply reader(s) '
                      'on the bridge service (exactly one client required)')
    if len(status_publishers) != 1:
        return None, f'{len(status_publishers)} publishers of {s.writer_status} (exactly one required)'
    rq, rr, st = request_writers[0], reply_readers[0], status_publishers[0]
    for label, e in (('client', rq), ('client', rr), ('status publisher', st)):
        if (e.node_name, e.node_namespace) != (s.writer_node, '/'):
            return None, f'{label} belongs to {e.node_namespace.rstrip("/")}/{e.node_name}, not /{s.writer_node}'
        if not any(_gid(e)):
            return None, f'{label} has a zero GID'
    if rq.topic_type != REQUEST_TYPE or rr.topic_type != REPLY_TYPE:
        return None, f'client types {rq.topic_type}, {rr.topic_type}'
    if st.topic_type != 'std_msgs/msg/String':
        return None, f'status publisher type {st.topic_type}'
    parts = {participant(_gid(rq)), participant(_gid(rr)), participant(_gid(st))}
    if len(parts) != 1:
        return None, 'client and status publisher are in different DDS participants'
    return dict(node=s.writer_node, participant=parts.pop(), request_writer=_gid(rq).hex(),
                reply_reader=_gid(rr).hex(), status_publisher=_gid(st).hex()), ''


def server_identity(request_readers, reply_writers, node, namespace):
    """(pin | None, reason): exactly one server of a service, owned by ``namespace``/``node``."""
    if len(request_readers) != 1 or len(reply_writers) != 1:
        return None, (f'{len(request_readers)} server request reader(s) and {len(reply_writers)} reply writer(s) '
                      '(exactly one server required)')
    rq, rr = request_readers[0], reply_writers[0]
    for e in (rq, rr):
        if (e.node_name, e.node_namespace) != (node, namespace):
            return None, f'server belongs to {e.node_namespace.rstrip("/")}/{e.node_name}'
        if not any(_gid(e)):
            return None, 'server has a zero GID'
    if participant(_gid(rq)) != participant(_gid(rr)):
        return None, 'server endpoints are in different DDS participants'
    return dict(node=f'{namespace.rstrip("/")}/{node}', participant=participant(_gid(rq)),
                request_reader=_gid(rq).hex(), reply_writer=_gid(rr).hex()), ''


# ------------------------------------------------------------------------- arming conditions (R)
def writer_status_error(source, status, age_s):
    """A5: the writer reports the stop-only HIL authority, fresh, with no violation."""
    if not isinstance(status, dict) or age_s is None or age_s > WRITER_STALE_S:
        return f'{SOURCES[source].writer_node} status missing or older than {WRITER_STALE_S:g} s'
    if status.get('deployment_profile') != HIL_PROFILE or status.get('execute_actions') is not True:
        return (f'{SOURCES[source].writer_node} reports profile {status.get("deployment_profile")!r}, '
                f'execute_actions {status.get("execute_actions")!r}')
    if source == 'yield':
        authority = status.get('action_authority')
        if not isinstance(authority, dict) or authority.get('granted') != ['stop'] \
                or authority.get('deployment_profile') != HIL_PROFILE or authority.get('violation_count') != 0:
            return f'coordinator action authority is not stop-only without violations: {authority!r}'[:200]
    else:
        if status.get('execution_mode') != 'active' or status.get('action_violations') != 0:
            return (f'supervisor execution_mode {status.get("execution_mode")!r}, '
                    f'action_violations {status.get("action_violations")!r}')
    return ''


def relay_error(status, age_s, vehicle_domain, replica_domain):
    """A4: the S2 relay is fresh, intact and trusts the vehicle gate."""
    if not isinstance(status, dict) or age_s is None or age_s > RELAY_STALE_S:
        return f'relay status missing or older than {RELAY_STALE_S:g} s'
    if status.get('vehicle_domain') != vehicle_domain or status.get('replica_domain') != replica_domain:
        return 'relay reports other domains'
    if status.get('ok') is not True:
        return 'relay not ok: ' + str(status.get('error'))[:160]
    trust = status.get('gate_trust')
    if status.get('gate_trusted') is not True or not isinstance(trust, dict) or type(trust.get('session')) is not int:
        return 'vehicle gate not trusted by the relay (S2): ' + str((trust or {}).get('reason'))[:160]
    return ''


def relay_pin(status):
    trust = status['gate_trust']
    return dict(session=trust['session'], vehicle_gid=trust.get('vehicle_gid'))


def vehicle_half_error(source, vstatus, age_s):
    """A3 + V health: BRIDGE-V reports exactly one gate server, no other bridge for this source,
    an endpoint inventory of one client only, and no latched fault."""
    if not isinstance(vstatus, dict) or age_s is None or age_s > VSTATUS_STALE_S:
        return f'BRIDGE-V status missing or older than {VSTATUS_STALE_S:g} s'
    if vstatus.get('source') != source:
        return 'BRIDGE-V serves another source'
    if vstatus.get('fault'):
        return 'BRIDGE-V fault: ' + str(vstatus['fault'])[:160]
    if not vstatus.get('gate_server'):
        return 'vehicle gate set_stop server not unique: ' + str(vstatus.get('gate_reason'))[:160]
    if vstatus.get('others'):
        return 'another stop bridge for this source in the vehicle domain: ' + ', '.join(vstatus['others'])[:160]
    if vstatus.get('own_endpoints') != 'one gate client only':
        return 'BRIDGE-V endpoint inventory: ' + str(vstatus.get('own_endpoints'))[:160]
    return ''


CONDITIONS = ('A1_authorization', 'A2_isolation', 'A3_vehicle_gate', 'A4_relay_gate_trust', 'A5_writer',
              'A6_identity', 'A7_uniqueness', 'health')


class Arming:
    """BRIDGE-R arming state. DISARMED -> ARMED once every condition holds; ARMED -> DISARMED-FAULT on any
    failed condition or changed pin, latched for the life of the process (never re-armed, never a release)."""

    def __init__(self, source):
        self.source = source
        self.state = 'DISARMED'
        self.epoch = 0
        self.pins = None
        self.fault = ''
        self.faulted_at = None
        self.conditions = {name: (False, 'not evaluated') for name in CONDITIONS}

    @property
    def armed(self):
        return self.state == 'ARMED'

    def latch(self, now, reason):
        if self.state != 'DISARMED-FAULT':
            self.state, self.fault, self.faulted_at = 'DISARMED-FAULT', str(reason)[:300], now
            return True
        return False

    def evaluate(self, now, conditions, pins):
        """``conditions``: name -> '' (holds) or why not; ``pins``: identities that must not change while
        armed. Returns 'arm', 'fault' or None."""
        self.conditions = {name: (not conditions.get(name, 'not evaluated'), conditions.get(name, 'not evaluated')
                                  or 'ok') for name in CONDITIONS}
        failed = [f'{name}: {conditions.get(name, "not evaluated")}' for name in CONDITIONS
                  if conditions.get(name, 'not evaluated')]
        if self.state == 'DISARMED-FAULT':
            return None
        if self.state == 'ARMED':
            if failed:
                return 'fault' if self.latch(now, failed[0]) else None
            changed = [k for k in self.pins if pins.get(k) != self.pins[k]]
            if changed:
                return 'fault' if self.latch(now, 'pinned identity changed: ' + ', '.join(sorted(changed))) else None
            return None
        if failed:
            return None
        self.state, self.epoch, self.pins = 'ARMED', self.epoch + 1, dict(pins)
        return 'arm'


# ------------------------------------------------------------------------- request ledger (R)
class Ledger:
    """BRIDGE-R per-request bookkeeping. ``admit`` decides whether a writer request may go to BRIDGE-V;
    ``answer`` maps BRIDGE-V's answer to what the writer receives (``None`` = no answer at all)."""

    def __init__(self, source):
        self.source = source
        self.next_id = 1
        self.pending = {}           # id -> dict(stop, t, header)
        self.closed = set()         # ids answered (a second answer is a protocol violation)
        self.expired = set()        # ids given up here (uncertain); a later answer is only recorded
        self.sent_times = deque()
        self.recent = deque(maxlen=RECENT)
        self.counts = dict(requests=0, forwarded=0, answered_true=0, answered_false=0, not_sent=0,
                           no_answer=0, expired=0, refused_source=0, refused_identity=0, refused_bounds=0,
                           refused_age=0, refused_disarmed=0, late_answers=0)
        self.latency = deque(maxlen=2000)   # (id, total_s, call_s)

    def refuse(self, now, stop, request_source, counter, reason):
        self.counts['requests'] += 1
        self.counts[counter] += 1
        self.counts['not_sent'] += 1
        self.recent.append(dict(id=None, stop=stop, request_source=str(request_source)[:80], outcome='not_sent',
                                reason=reason, t=round(now, 3)))
        return NOT_SENT + reason

    def admit(self, now, stop, request_source):
        """(id, '') to forward, or (None, (counter, reason)) when refused for certain before sending."""
        if type(stop) is not bool:
            return None, ('refused_source', 'malformed stop flag')
        if type(request_source) is not str or request_source != SOURCES[self.source].request_source:
            return None, ('refused_source', f'request_source {request_source!r} is not this bridge\'s source')
        if len(self.pending) >= MAX_IN_FLIGHT:
            return None, ('refused_bounds', f'{len(self.pending)} requests already in flight (max {MAX_IN_FLIGHT})')
        while self.sent_times and now - self.sent_times[0] >= RATE_WINDOW_S:
            self.sent_times.popleft()
        if len(self.sent_times) >= MAX_RATE:
            return None, ('refused_bounds', f'more than {MAX_RATE} requests within {RATE_WINDOW_S:g} s')
        rid = self.next_id
        self.next_id += 1
        self.sent_times.append(now)
        self.counts['requests'] += 1
        self.counts['forwarded'] += 1
        return rid, ''

    def track(self, rid, now, stop, header):
        self.pending[rid] = dict(stop=stop, t=now, header=header)

    def answer(self, now, frame):
        """(header | None, response | None, record). response None: send nothing to the writer."""
        rid = frame['id']
        outcome = frame['outcome']
        if outcome not in OUTCOMES:
            raise ProtocolError(f'unknown answer outcome {outcome!r}')
        if type(rid) is int and rid in self.expired:
            # Given up here already (uncertain): never answered now, only recorded.
            self.expired.discard(rid)
            self.closed.add(rid)
            self.counts['late_answers'] += 1
            record = dict(id=rid, outcome='late_' + outcome, success=frame['success'], t=round(now, 3))
            self.recent.append(record)
            return None, None, record
        if type(rid) is not int or rid not in self.pending:
            raise ProtocolError(f'answer for unknown or repeated request id {rid!r}')
        self.closed.add(rid)
        entry = self.pending.pop(rid)
        record = dict(id=rid, stop=entry['stop'], outcome=outcome, total_s=round(now - entry['t'], 4),
                      call_s=frame['call_s'], t=round(now, 3))
        if outcome == 'answered':
            if type(frame['success']) is not bool or type(frame['message']) is not str:
                raise ProtocolError('answered frame without a boolean success and a string message')
            self.counts['answered_true' if frame['success'] else 'answered_false'] += 1
            if isinstance(frame['call_s'], (int, float)):
                self.latency.append((rid, now - entry['t'], float(frame['call_s'])))
            response = (frame['success'], frame['message'])
        elif outcome == 'not_sent':
            self.counts['not_sent'] += 1
            response = (False, NOT_SENT + str(frame['message'])[:200])
        else:
            self.counts['no_answer'] += 1
            response = None
        record['success'] = None if response is None else response[0]
        self.recent.append(record)
        return entry['header'], response, record

    def expire(self, now):
        """Requests without any answer frame for R_ANSWER_WAIT_S: uncertain, never answered."""
        out = []
        for rid, entry in list(self.pending.items()):
            if now - entry['t'] > R_ANSWER_WAIT_S:
                self.pending.pop(rid)
                self.expired.add(rid)
                self.counts['expired'] += 1
                self.recent.append(dict(id=rid, stop=entry['stop'], outcome='expired', t=round(now, 3)))
                out.append(rid)
        return out

    def status(self):
        return dict(counts=dict(self.counts), in_flight=len(self.pending), recent=list(self.recent))


# ------------------------------------------------------------------------- vehicle half (V)
class VehicleHalf:
    """BRIDGE-V decisions. It calls the gate only while armed by BRIDGE-R in the current epoch, with a fresh
    heartbeat, the same single gate server it was armed with, its own source, and a fresh request."""

    def __init__(self, source):
        self.source = source
        self.state = 'WAITING'          # WAITING -> ARMED -> FAULT (latched)
        self.epoch = None
        self.server = None              # pinned gate server
        self.fault = ''
        self.last_heartbeat = None
        self.counts = dict(calls=0, not_sent=0, no_answer=0, late_answers=0)

    def latch(self, reason):
        if self.state != 'FAULT':
            self.state, self.fault = 'FAULT', str(reason)[:300]

    def on_arm(self, now, frame, server):
        if self.state != 'WAITING':
            self.latch('second ARM frame (a bridge is armed once per process)')
            return
        if frame['source'] != self.source:
            self.latch(f'ARM for source {frame["source"]!r}')
            return
        if server is None or frame['gate_server'] != server:
            self.latch('ARM names another gate server than the one seen here')
            return
        self.state, self.epoch, self.server, self.last_heartbeat = 'ARMED', frame['epoch'], dict(server), now

    def on_heartbeat(self, now, frame):
        """Freshness is BRIDGE-R's send time (same host, monotonic clock), never the receipt time: heartbeats
        queued in the pipe while this half was frozen must not look fresh when it resumes."""
        if self.state == 'ARMED':
            sent = frame['t']
            if frame['epoch'] != self.epoch:
                self.latch('heartbeat of another arming epoch')
            elif not isinstance(sent, (int, float)) or isinstance(sent, bool) or not math.isfinite(sent) or sent > now + .01:
                self.latch('heartbeat with an invalid send time')
            else:
                self.last_heartbeat = max(self.last_heartbeat, sent)

    def on_disarm(self, frame):
        self.latch('disarmed by BRIDGE-R: ' + str(frame['reason'])[:200])

    def tick(self, now, server, gap_s):
        if gap_s is not None and gap_s > STALL_S:
            self.latch(f'BRIDGE-V loop stalled for {gap_s:.2f} s')
        if self.state == 'ARMED':
            if now - self.last_heartbeat > HEARTBEAT_STALE_S:
                self.latch(f'no BRIDGE-R heartbeat for {now - self.last_heartbeat:.2f} s')
            elif server != self.server:
                self.latch('vehicle gate set_stop server changed or is no longer unique')

    def decide(self, now, frame, server, ready):
        """'' to call the gate now, else the reason it is certainly not sent."""
        if self.state != 'ARMED':
            reason = 'bridge not armed' + (f' ({self.fault})' if self.fault else '')
        elif frame['epoch'] != self.epoch:
            reason = 'request of another arming epoch'
        elif type(frame['request_source']) is not str or frame['request_source'] != SOURCES[self.source].request_source:
            reason = f'request_source {frame["request_source"]!r} is not this bridge\'s source'
            self.latch('foreign source reached BRIDGE-V: ' + repr(frame['request_source'])[:80])
        elif type(frame['stop']) is not bool:
            reason = 'malformed stop flag'
        elif not isinstance(frame['t_r'], (int, float)) or not math.isfinite(frame['t_r']) \
                or now - frame['t_r'] > REQUEST_MAX_AGE_S:
            reason = f'request older than {REQUEST_MAX_AGE_S:g} s when it reached BRIDGE-V'
        elif now - self.last_heartbeat > HEARTBEAT_STALE_S:
            reason = 'BRIDGE-R heartbeat stale'
            self.latch(reason)
        elif server != self.server:
            reason = 'vehicle gate set_stop server changed or is no longer unique'
            self.latch(reason)
        elif not ready:
            reason = 'vehicle gate set_stop service not ready'
        else:
            self.counts['calls'] += 1
            return ''
        self.counts['not_sent'] += 1
        return reason
