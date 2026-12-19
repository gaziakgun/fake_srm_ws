"""H2 S2: gate identity across the one-way context relay. Pure logic and framing (no DDS)."""
import io
import json
from types import SimpleNamespace as NS

import pytest

from vehicle_test_tools import gate_identity as G
from vehicle_test_tools import vehicle_context_relay as R
from vehicle_test_tools import vehicle_shadow as V

REL, BE, TL, VOL = 'reliable', 'best_effort', 'transient_local', 'volatile'
A, B = 'aa'*12, 'bb'*12


def ep(gid=A, reliability=REL, durability=TL, type_=G.GATE_TYPE, node='vehicle_cmd_gate', ns='/control'):
    return NS(node_name=node, node_namespace=ns, topic_type=type_, endpoint_gid=list(bytes.fromhex(gid)),
              qos_profile=NS(reliability=reliability, durability=durability))


def trust(*endpoints):
    return G.endpoint_trust(list(endpoints), REL, TL)


# ------------------------------------------------------------------ endpoint rule

def test_single_trusted_gate_publisher():
    gid, reason, detail = trust(ep())
    assert gid == A and reason == '' and detail[0]['node'] == 'vehicle_cmd_gate'


@pytest.mark.parametrize('endpoints, words', [
    ((), 'no gate'),
    ((ep(), ep(B)), '2 gate is_stopped publishers'),
    ((ep('00'*12),), 'zero GID'),
    ((ep(type_='std_msgs/msg/Bool'),), 'type'),
    ((ep(reliability=BE),), 'not RELIABLE'),
    ((ep(durability=VOL),), 'not TRANSIENT_LOCAL'),
])
def test_untrusted_gate_publishers(endpoints, words):
    gid, reason, _ = trust(*endpoints)
    assert gid is None and words in reason


def test_coordinator_rule_is_the_same_rule():
    """Same as cuip_v2x_emergency_yield state_endpoint / trusted_endpoint: count 1, non-zero GID,
    RELIABLE, TRANSIENT_LOCAL (the type check is an addition)."""
    assert trust(ep(B))[0] == B
    assert trust(ep(), ep())[0] is None


# --------------------------------------------------------------------------- tap

def opened(tap, gid=A):
    generation = tap.evaluate(*trust(ep(gid)))
    assert generation is not None
    return generation


def test_tap_opens_one_session_and_forwards_only_its_reader():
    tap = G.GateTap()
    g = opened(tap)
    assert tap.evaluate(*trust(ep())) is None            # unchanged: same reader
    assert tap.receive(g, b'x', A)
    events = tap.drain()
    assert events[0][0] == 'state' and events[0][1]['trusted'] and events[0][1]['session'] == 1
    assert events[1] == ('data', 1, b'x')
    assert not tap.receive(g - 1, b'old', A) and tap.counts['dropped_old_reader'] == 1
    assert tap.drain() == []


@pytest.mark.parametrize('second', [(), (ep(), ep(B)), (ep(durability=VOL),), (ep(reliability=BE),),
                                    (ep('00'*12),)])
def test_any_loss_of_trust_closes_the_session_and_its_reader(second):
    tap = G.GateTap()
    g = opened(tap)
    tap.drain()
    assert tap.evaluate(*trust(*second)) is None
    (kind, state), = tap.drain()
    assert kind == 'state' and not state['trusted'] and state['gid'] is None and state['reason']
    assert not tap.receive(g, b'queued', A)          # the closed session's reader is dead
    assert tap.drain() == [] and tap.counts['forwarded'] == 0


def test_replacement_closes_then_opens_a_new_session_with_a_new_reader():
    tap = G.GateTap()
    g1 = opened(tap)
    tap.receive(g1, b'from A', A)
    tap.drain()
    g2 = tap.evaluate(*trust(ep(B)))
    assert g2 is not None and g2 > g1
    states = tap.drain()
    assert [(s[1]['trusted'], s[1]['session']) for s in states] == [(False, 1), (True, 2)]
    assert 'replaced' in states[0][1]['reason']
    assert not tap.receive(g1, b'from A, queued', B)  # old reader, even with the new graph
    assert tap.receive(g2, b'from B', B)
    assert tap.drain() == [('data', 2, b'from B')]


def test_gate_restart_after_absence_is_a_new_session():
    tap = G.GateTap()
    opened(tap)
    tap.evaluate(*trust())
    g = tap.evaluate(*trust(ep(B)))
    assert g is not None and tap.session == 2 and tap.gid == B


def test_trust_regained_by_the_same_publisher_is_still_a_new_session():
    tap = G.GateTap()
    opened(tap)
    tap.evaluate(*trust(ep(), ep(B)))
    assert opened(tap) and tap.session == 2


def test_graph_mismatch_at_receipt_drops_and_closes():
    tap = G.GateTap()
    g = opened(tap)
    tap.drain()
    assert not tap.receive(g, b'?', None)            # duplicate appeared just before receipt
    assert not tap.trusted and tap.counts['dropped_graph_mismatch'] == 1
    assert [e[0] for e in tap.drain()] == ['state']
    assert not tap.receive(g, b'?', A)


def test_stall_closes_and_a_new_session_rereads():
    tap = G.GateTap()
    g = opened(tap)
    tap.drain()
    tap.stall(2.5)
    assert not tap.trusted and tap.counts['stalls'] == 1 and 'stalled' in tap.reason
    assert not tap.receive(g, b'queued during stall', A)
    g2 = opened(tap)
    assert g2 > g and tap.session == 2


def test_stall_while_untrusted_still_invalidates_readers():
    tap = G.GateTap()
    g = opened(tap)
    tap.evaluate(*trust())
    tap.stall(3.)
    assert tap.generation > g + 1 and tap.counts['stalls'] == 0


def test_untrusted_reason_changes_are_reported_once():
    tap = G.GateTap()
    tap.evaluate(*trust())
    tap.evaluate(*trust())
    tap.evaluate(*trust(ep(), ep(B)))
    assert [e[1]['reason'][:10] for e in tap.drain()] == ['no gate is', '2 gate is_']


def test_event_queue_is_bounded():
    tap = G.GateTap()
    g = opened(tap)
    with pytest.raises(OverflowError):
        for _ in range(G.MAX_EVENTS + 1):
            tap.receive(g, b'x', A)


# ------------------------------------------------------------------------ mirror

class Pubs:
    def __init__(self):
        self.created, self.destroyed, self.sent = [], [], []

    def create(self):
        pub = object()
        self.created.append(pub)
        return pub

    def destroy(self, pub):
        self.destroyed.append(pub)

    def publish(self, pub, payload):
        self.sent.append((pub, payload))


def mirror():
    p = Pubs()
    return G.GateMirror(p.create, p.destroy, p.publish), p


def st(trusted=True, session=1, gid=A, reason=''):
    return dict(trusted=trusted, session=session, gid=gid if trusted else None, reason=reason)


def test_mirror_has_no_publisher_before_a_trusted_session():
    m, p = mirror()
    assert not m.on_data(1, b'x') and p.created == [] and not m.status()['trusted']
    m.on_state(0., st(False, 0, reason='no gate is_stopped publisher'))
    assert p.created == [] and 'no gate' in m.reason


def test_mirror_session_lifetime_and_forwarding():
    m, p = mirror()
    m.on_state(0., st())
    m.on_state(.5, st())                         # heartbeat: same publisher
    assert len(p.created) == 1
    assert m.on_data(1, b'x') and p.sent == [(p.created[0], b'x')]
    assert not m.on_data(2, b'other session') and m.counts['dropped_other_session'] == 1
    status = m.status()
    assert status['trusted'] and status['vehicle_gid'] == A and status['session'] == 1


def test_mirror_withdraws_on_untrusted_and_never_reopens_a_closed_session():
    m, p = mirror()
    m.on_state(0., st())
    m.on_state(.1, st(False, 1, reason='2 gate is_stopped publishers'))
    assert p.destroyed == p.created and m.publisher is None and '2 gate' in m.reason
    m.on_state(.2, st())                         # late or repeated state for the closed session
    assert len(p.created) == 1 and 'closed' in m.reason
    assert not m.on_data(1, b'stale') and p.sent == []


def test_mirror_new_session_is_a_new_publisher_and_nothing_is_replayed():
    m, p = mirror()
    m.on_state(0., st())
    m.on_data(1, b'A')
    m.on_state(.1, st(True, 2, gid=B))           # replacement without an untrusted state between
    assert len(p.created) == 2 and p.destroyed == [p.created[0]] and m.session == 2
    assert p.sent == [(p.created[0], b'A')]      # nothing re-sent on the new publisher
    m.on_data(2, b'B')
    assert p.sent[-1] == (p.created[1], b'B') and m.status()['vehicle_gid'] == B


def test_mirror_refuses_an_older_session():
    m, p = mirror()
    m.on_state(0., st(True, 3))
    m.on_state(.1, st(True, 2))
    assert m.publisher is None and len(p.created) == 1 and m.highest == 3


@pytest.mark.parametrize('bad', [None, [], dict(trusted='yes', session=1), dict(trusted=True, session=0),
                                 dict(trusted=True, session='1'), dict(trusted=True, session=True)])
def test_mirror_treats_malformed_state_as_untrusted(bad):
    m, p = mirror()
    m.on_state(0., st())
    m.on_state(.1, bad)
    assert m.publisher is None


def test_mirror_withdraws_on_stale_tap_gate_state():
    m, p = mirror()
    m.on_state(0., st())
    m.tick(.2)
    m.tick(1.1)
    assert m.publisher is not None
    m.tick(1.3)
    assert m.publisher is None and 'stale' in m.reason
    m.on_state(1.4, st())                        # the tap resumes the same session: stays closed
    assert m.publisher is None


def test_mirror_withdraws_on_relay_error_and_on_its_own_stall():
    m, p = mirror()
    m.on_state(0., st())
    m.tick(.1, 'vehicle tap status stale')
    assert m.publisher is None and m.reason.startswith('relay')
    m.on_state(.2, st(True, 2))
    m.tick(.3)
    m.tick(1.5)                                  # status loop did not run for 1.2 s
    assert m.publisher is None and 'stalled' in m.reason
    m.on_state(1.6, st(True, 3))
    assert m.publisher is not None and m.session == 3


def test_tap_and_mirror_together_through_the_pipe():
    """Events from GateTap, framed, read and dispatched into GateMirror, in pipe order."""
    tap, (m, p) = G.GateTap(), mirror()
    g1 = opened(tap)
    tap.receive(g1, b'A1', A)
    tap.evaluate(*trust(ep(), ep(B)))           # duplicate
    tap.receive(g1, b'D1', A)                    # dropped in the tap
    g2 = tap.evaluate(*trust(ep(B)))
    tap.receive(g1, b'A-queued', B)              # old reader: dropped
    tap.receive(g2, b'B1', B)
    stream = io.BytesIO()
    for event in tap.drain():
        stream.write(R.frame(R.GATE, 0, json.dumps(event[1]).encode()) if event[0] == 'state'
                     else R.gate_data_frame(event[1], event[2]))
    stream.seek(0)
    t = [0.]

    def gate_state(s):
        t[0] += .01
        m.on_state(t[0], s)
    while True:
        try:
            frame = R.read_frame(stream)
        except EOFError:
            break
        R.dispatch(*frame, on_status=None, on_gate_state=gate_state, on_gate_data=m.on_data, on_data=None)
    assert [payload for _, payload in p.sent] == [b'A1', b'B1']
    assert p.sent[0][0] is p.created[0] and p.sent[1][0] is p.created[1] and p.destroyed == [p.created[0]]


# ----------------------------------------------------------------------- framing

def test_gate_frames_round_trip_and_reject_corruption():
    stream = io.BytesIO(R.frame(R.GATE, 0, b'{}') + R.gate_data_frame(7, b'abc'))
    assert R.read_frame(stream) == (R.GATE, 0, b'{}')
    kind, index, payload = R.read_frame(stream)
    assert (kind, index) == (R.GATE_DATA, 0) and R.SESSION.unpack(payload[:8]) == (7,) and payload[8:] == b'abc'
    for bad in (R.HEADER.pack(R.MAGIC, R.GATE, 1, 0), R.HEADER.pack(R.MAGIC, R.GATE_DATA, 0, 8),
                R.HEADER.pack(b'EYR1', R.DATA, 0, 0)):
        with pytest.raises(ValueError):
            R.read_frame(io.BytesIO(bad + b'x'*8))


def test_plain_data_for_the_gate_topic_is_a_protocol_violation():
    assert V.CONTEXT_TOPICS[R.GATE_INDEX] == G.GATE_TOPIC == V.GATE_TOPIC
    seen = []
    R.dispatch(R.DATA, 0, b'odom', on_status=None, on_gate_state=None, on_gate_data=None,
               on_data=lambda i, b: seen.append((i, b)))
    assert seen == [(0, b'odom')]
    with pytest.raises(ValueError, match='gate'):
        R.dispatch(R.DATA, R.GATE_INDEX, b'x', on_status=None, on_gate_state=None, on_gate_data=None,
                   on_data=lambda *_: None)


def test_tap_still_holds_no_publisher_and_reads_nothing():
    import inspect
    tap = inspect.getsource(R.run_tap)
    assert 'stdin' not in tap and '.read(' not in tap and 'create_publisher' not in tap.replace('Inert', '')
    assert 'create_client' not in tap and 'create_service' not in tap


# ----------------------------------------------------------------- replica graph

class Graph:
    def __init__(self, gate_publishers):
        self.gate = gate_publishers

    def get_publishers_info_by_topic(self, topic):
        if topic == G.GATE_TOPIC:
            return [NS(node_name=n) for n in self.gate]
        return [NS(node_name=V.MIRROR_NODE)] if topic in V.CONTEXT_TOPICS else []


def test_withdrawn_gate_state_refuses_delivery_and_only_the_mirror_may_own_it():
    assert 'withdrawn' in V.context_publishers_error(Graph([]))
    assert V.context_publishers_error(Graph([V.MIRROR_NODE])) == ''
    assert 'context mirror' in V.context_publishers_error(Graph(['impostor']))
    assert 'context mirror' in V.context_publishers_error(Graph([V.MIRROR_NODE, V.MIRROR_NODE]))
