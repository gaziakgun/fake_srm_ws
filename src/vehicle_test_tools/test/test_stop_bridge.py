"""H2 S1 per-source stop bridge (bench prototype): pure logic (stop_bridge.py) and source constraints."""
import inspect
import io
import re
from types import SimpleNamespace as NS

import pytest

from vehicle_test_tools import stop_bridge as B
from vehicle_test_tools import vehicle_stop_bridge as VB

YIELD, WATCHDOG = B.SOURCES['yield'].request_source, B.SOURCES['watchdog'].request_source
SPELLINGS = ['', ' ', 'cuip_v2x_emergency_yield ', ' cuip_v2x_emergency_yield', 'CUIP_V2X_EMERGENCY_YIELD',
             'cuip_v2x_emergency_yield\x00', 'cuip_v2x_emergency_yield\n', 'cuip-v2x-emergency-yield',
             'cuip_v2x_emergency_yield_watchdog', 'cuip_v2x_emergency_yield_watchdog ',
             'cuip_v2x_emergency_yield_watchdo', 'cuip_v2x_emergency_yieldd', 'vehicle_cmd_gate', 'autoware',
             'h1b_other_source', 'cuip_v2x_emergency_yield/watchdog', 'cuip_v2x_emergency_yіeld']  # last: Cyrillic i


def gid(participant, entity):
    return bytes([participant] * 12) + bytes([0, 0, entity, 3]) + bytes(8)


def ep(node, participant, entity, topic_type, namespace='/'):
    return NS(node_name=node, node_namespace=namespace, topic_type=topic_type, endpoint_gid=gid(participant, entity))


def yield_client(participant=7):
    return ([ep('emergency_yield', participant, 1, B.REQUEST_TYPE)], [ep('emergency_yield', participant, 2, B.REPLY_TYPE)],
            [ep('emergency_yield', participant, 3, 'std_msgs/msg/String')])


# ------------------------------------------------------------------------- isolation
@pytest.mark.parametrize('vehicle,replica', [(5, 174), (0, 174), (127, 174), (233, 174), (173, 173), (173, 5),
                                             ('173', 174), (173.0, 174), (True, 174)])
def test_operational_or_invalid_domains_are_refused(vehicle, replica):
    with pytest.raises(ValueError):
        B.bench_domains(vehicle, replica)


def test_bench_domains_and_environment():
    assert B.bench_domains(173, 174) == (173, 174)
    assert B.bench_environment_error({'ROS_LOCALHOST_ONLY': '1'}) == ''
    assert B.bench_environment_error({})
    assert B.bench_environment_error({'ROS_LOCALHOST_ONLY': '0'})
    for key in ('CYCLONEDDS_URI', 'FASTRTPS_DEFAULT_PROFILES_FILE', 'ROS_DISCOVERY_SERVER'):
        assert key in B.bench_environment_error({'ROS_LOCALHOST_ONLY': '1', key: 'x'})


def test_supervisor_refuses_domain_5_before_starting_anything(monkeypatch):
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.setenv('ROS_DOMAIN_ID', '5')
    with pytest.raises(SystemExit, match='operational vehicle domains'):
        VB.main(['--source', 'yield', '--vehicle-domain', '5', '--replica-domain', '174'])
    monkeypatch.setenv('ROS_DOMAIN_ID', '173')
    monkeypatch.setenv('CYCLONEDDS_URI', 'file:///vehicle.xml')
    with pytest.raises(SystemExit, match='CYCLONEDDS_URI'):
        VB.main(['--source', 'yield', '--vehicle-domain', '173', '--replica-domain', '174'])


def test_arm_reference():
    assert B.arm_reference_error('run-12:A4-2026-001') == ''
    assert 'not authorized' in B.arm_reference_error(None)
    for bad in ('', 'run12', ':ref', 'run:', 'run 1:ref', 'run:ref;rm', 'a' * 70 + ':ref'):
        assert B.arm_reference_error(bad), bad


# ------------------------------------------------------------------------- frames
def test_frames_round_trip_and_pipe_direction():
    req = dict(id=1, epoch=1, stop=True, request_source=YIELD, t_r=1.5)
    kind, payload = B.read_frame(io.BytesIO(B.encode(B.REQUEST, req, B.PIPE_A)), B.PIPE_A)
    assert (kind, payload) == (B.REQUEST, req)
    with pytest.raises(B.ProtocolError):
        B.encode(B.ANSWER, dict(id=1, outcome='answered', success=True, message='', call_s=0.), B.PIPE_A)
    with pytest.raises(B.ProtocolError):
        B.encode(B.REQUEST, dict(req, extra=1), B.PIPE_A)
    # A pipe-A frame arriving on pipe B (or the reverse) is a protocol violation.
    with pytest.raises(B.ProtocolError):
        B.read_frame(io.BytesIO(B.encode(B.REQUEST, req, B.PIPE_A)), B.PIPE_B)


@pytest.mark.parametrize('mutate', ['magic', 'kind', 'size', 'json', 'keys', 'truncated'])
def test_corrupt_frames_fail_closed(mutate):
    good = B.encode(B.HEARTBEAT, dict(epoch=1, t=2.), B.PIPE_A)
    body = good[B.HEADER.size:]
    data = {'magic': b'EYB0' + good[4:], 'kind': good[:4] + bytes([99]) + good[5:],
            'size': B.HEADER.pack(B.MAGIC, B.HEARTBEAT, B.MAX_FRAME + 1) + body,
            'json': B.HEADER.pack(B.MAGIC, B.HEARTBEAT, 3) + b'{x}',
            'keys': B.HEADER.pack(B.MAGIC, B.HEARTBEAT, 8) + b'{"t":1}',
            'truncated': good[:-2]}[mutate]
    with pytest.raises((B.ProtocolError, EOFError)):
        B.read_frame(io.BytesIO(data), B.PIPE_A)


def test_largest_frame_fits_an_atomic_pipe_write():
    assert B.HEADER.size + B.MAX_FRAME <= 4096


# ------------------------------------------------------------------------- caller identity
def test_client_identity_binds_client_to_writer_status_participant():
    pin, reason = B.client_identity('yield', *yield_client())
    assert reason == '' and pin['node'] == 'emergency_yield' and pin['participant'] == (bytes([7]) * 12).hex()


@pytest.mark.parametrize('case', ['second_client', 'no_client', 'impostor_same_name_other_participant',
                                  'wrong_node', 'namespaced', 'status_missing', 'status_duplicated',
                                  'status_other_participant', 'zero_gid', 'wrong_type', 'watchdog_node_on_yield'])
def test_client_identity_refuses(case):
    rq, rr, st = yield_client()
    if case == 'second_client':
        rq, rr = rq + [ep('emergency_yield', 9, 1, B.REQUEST_TYPE)], rr + [ep('emergency_yield', 9, 2, B.REPLY_TYPE)]
    elif case == 'no_client':
        rq, rr = [], []
    elif case == 'impostor_same_name_other_participant':
        rq, rr = [ep('emergency_yield', 9, 1, B.REQUEST_TYPE)], [ep('emergency_yield', 9, 2, B.REPLY_TYPE)]
    elif case == 'wrong_node':
        rq = [ep('rogue', 7, 1, B.REQUEST_TYPE)]
    elif case == 'namespaced':
        rq = [ep('emergency_yield', 7, 1, B.REQUEST_TYPE, namespace='/x')]
    elif case == 'status_missing':
        st = []
    elif case == 'status_duplicated':
        st = st + [ep('emergency_yield', 9, 3, 'std_msgs/msg/String')]
    elif case == 'status_other_participant':
        st = [ep('emergency_yield', 9, 3, 'std_msgs/msg/String')]
    elif case == 'zero_gid':
        rq = [NS(node_name='emergency_yield', node_namespace='/', topic_type=B.REQUEST_TYPE, endpoint_gid=bytes(24))]
    elif case == 'wrong_type':
        rq = [ep('emergency_yield', 7, 1, 'std_srvs::srv::dds_::Trigger_Request_')]
    elif case == 'watchdog_node_on_yield':
        rq, rr, st = ([ep('emergency_yield_supervisor', 7, i, t)] for i, t in
                      ((1, B.REQUEST_TYPE), (2, B.REPLY_TYPE), (3, 'std_msgs/msg/String')))
    pin, reason = B.client_identity('yield', rq, rr, st)
    assert pin is None and reason, case


def test_server_identity():
    rq, rr = [ep('vehicle_cmd_gate', 4, 1, B.REQUEST_TYPE, '/control')], [ep('vehicle_cmd_gate', 4, 2, B.REPLY_TYPE, '/control')]
    pin, _ = B.server_identity(rq, rr, *B.GATE_NODE)
    assert pin['node'] == '/control/vehicle_cmd_gate'
    assert B.server_identity(rq + rq, rr + rr, *B.GATE_NODE)[0] is None
    assert B.server_identity([], [], *B.GATE_NODE)[0] is None
    assert B.server_identity([ep('fake_gate', 4, 1, B.REQUEST_TYPE, '/control')], rr, *B.GATE_NODE)[0] is None
    assert B.server_identity(rq, [ep('vehicle_cmd_gate', 5, 2, B.REPLY_TYPE, '/control')], *B.GATE_NODE)[0] is None


# ------------------------------------------------------------------------- arming conditions
def coordinator(**k):
    s = dict(deployment_profile='hil_stop_only', execute_actions=True,
             action_authority=dict(deployment_profile='hil_stop_only', granted=['stop'], violation_count=0))
    s.update(k)
    return s


def supervisor(**k):
    return dict(dict(deployment_profile='hil_stop_only', execute_actions=True, execution_mode='active',
                     action_violations=0), **k)


def test_writer_status_rules():
    assert B.writer_status_error('yield', coordinator(), .1) == ''
    assert B.writer_status_error('watchdog', supervisor(), .1) == ''
    bad_yield = [coordinator(deployment_profile='in_lane_stop'), coordinator(execute_actions=False),
                 coordinator(action_authority=dict(deployment_profile='hil_stop_only', granted=['stop', 'velocity_limit'],
                                                   violation_count=0)),
                 coordinator(action_authority=dict(deployment_profile='hil_stop_only', granted=['stop'], violation_count=1)),
                 coordinator(action_authority=None), None]
    for status in bad_yield:
        assert B.writer_status_error('yield', status, .1), status
    assert B.writer_status_error('yield', coordinator(), B.WRITER_STALE_S + .1)
    assert B.writer_status_error('yield', coordinator(), None)
    for status in (supervisor(execution_mode='shadow'), supervisor(action_violations=2), supervisor(execute_actions=False),
                   supervisor(deployment_profile='')):
        assert B.writer_status_error('watchdog', status, .1), status
    # The coordinator's status is not a supervisor status and vice versa.
    assert B.writer_status_error('watchdog', coordinator(), .1)
    assert B.writer_status_error('yield', supervisor(), .1)


def relay(**k):
    return dict(dict(ok=True, vehicle_domain=173, replica_domain=174, gate_trusted=True,
                     gate_trust=dict(session=3, vehicle_gid='ab', reason='')), **k)


def test_relay_rules():
    assert B.relay_error(relay(), .2, 173, 174) == ''
    assert B.relay_pin(relay()) == dict(session=3, vehicle_gid='ab')
    for status, age in ((relay(), B.RELAY_STALE_S + .1), (relay(ok=False, error='tap stale'), .2),
                        (relay(gate_trusted=False), .2), (relay(gate_trust=dict(session=None)), .2),
                        (relay(vehicle_domain=5), .2), (None, .2)):
        assert B.relay_error(status, age, 173, 174), status


def vstatus(**k):
    return dict(dict(source='yield', state='WAITING', fault='', gate_server=dict(node='/control/vehicle_cmd_gate'),
                     gate_reason='', others=[], own_endpoints='one gate client only'), **k)


def test_vehicle_half_rules():
    assert B.vehicle_half_error('yield', vstatus(), .1) == ''
    for status, age in ((vstatus(), B.VSTATUS_STALE_S + .1), (vstatus(source='watchdog'), .1),
                        (vstatus(fault='x'), .1), (vstatus(gate_server=None, gate_reason='2 servers'), .1),
                        (vstatus(others=['_vehicle_test_stop_bridge_yield_9']), .1),
                        (vstatus(own_endpoints=dict(publishers=['/parameter_events'])), .1)):
        assert B.vehicle_half_error('yield', status, age), status


def ok_conditions(**k):
    return dict({name: '' for name in B.CONDITIONS}, **k)


def test_arming_needs_every_condition_and_latches_faults():
    a = B.Arming('yield')
    for name in B.CONDITIONS:
        assert a.evaluate(0., ok_conditions(**{name: 'no'}), dict(client='c')) is None and a.state == 'DISARMED', name
    assert a.conditions['health'] == (False, 'no')
    assert a.evaluate(1., ok_conditions(), dict(client='c', relay='r')) == 'arm' and a.armed and a.epoch == 1
    assert a.evaluate(1.1, ok_conditions(), dict(client='c', relay='r', server='s')) is None and a.armed
    assert a.evaluate(1.2, ok_conditions(), dict(client='c', relay='r2')) == 'fault'
    assert a.state == 'DISARMED-FAULT' and 'relay' in a.fault
    # Latched: conditions holding again never re-arm this process.
    assert a.evaluate(2., ok_conditions(), dict(client='c', relay='r')) is None and a.state == 'DISARMED-FAULT'
    b = B.Arming('watchdog')
    b.evaluate(0., ok_conditions(), dict(client='c'))
    assert b.evaluate(.1, ok_conditions(A4_relay_gate_trust='untrusted'), dict(client='c')) == 'fault'
    assert 'A4' in b.fault


# ------------------------------------------------------------------------- ledger (BRIDGE-R)
@pytest.mark.parametrize('key', ['yield', 'watchdog'])
def test_each_bridge_admits_only_its_own_source(key):
    own = B.SOURCES[key].request_source
    other = (set(B.SOURCES) - {key}).pop()
    ledger = B.Ledger(key)
    rid, why = ledger.admit(0., True, own)
    assert rid == 1 and why == ''
    for spelling in SPELLINGS + [B.SOURCES[other].request_source, None, 7, b'x']:
        if spelling == own:
            continue
        assert ledger.admit(10., False, spelling)[0] is None, spelling
    assert ledger.admit(10., 'false', own)[0] is None
    assert ledger.admit(10., 0, own)[0] is None


def test_ledger_bounds():
    ledger = B.Ledger('yield')
    a, _ = ledger.admit(0., True, YIELD)
    ledger.track(a, 0., True, 'h1')
    b, _ = ledger.admit(.1, True, YIELD)
    ledger.track(b, .1, True, 'h2')
    rid, (counter, reason) = ledger.admit(.2, True, YIELD)
    assert rid is None and counter == 'refused_bounds' and 'in flight' in reason
    ledger2 = B.Ledger('yield')
    for i in range(B.MAX_RATE):
        r, _ = ledger2.admit(i * .1, True, YIELD)
        ledger2.track(r, i * .1, True, None)
        ledger2.answer(i * .1, dict(id=r, outcome='not_sent', success=False, message='x', call_s=None))
    assert ledger2.admit(.5, True, YIELD)[0] is None
    assert ledger2.admit(1.05, True, YIELD)[0] is not None


def test_ledger_answers_verbatim_never_invents_and_stays_silent_when_uncertain():
    ledger = B.Ledger('yield')
    ids = []
    for t in (0., .3):
        rid, _ = ledger.admit(t, True, YIELD)
        ledger.track(rid, t, True, f'h{rid}')
        ids.append(rid)
    header, response, record = ledger.answer(.05, dict(id=ids[0], outcome='answered', success=True, message='',
                                                       call_s=.001))
    assert header == 'h1' and response == (True, '') and record['outcome'] == 'answered'
    header, response, _ = ledger.answer(.4, dict(id=ids[1], outcome='no_answer', success=None, message='t', call_s=None))
    assert response is None      # uncertain: the writer gets nothing and its own deadline latches
    rid, _ = ledger.admit(2., False, YIELD)
    ledger.track(rid, 2., False, 'h3')
    _, response, _ = ledger.answer(2.01, dict(id=rid, outcome='not_sent', success=False, message='bridge not armed',
                                              call_s=None))
    assert response == (False, B.NOT_SENT + 'bridge not armed')
    rid, _ = ledger.admit(3., False, YIELD)
    ledger.track(rid, 3., False, 'h4')
    _, response, _ = ledger.answer(3.01, dict(id=rid, outcome='answered', success=False, message='gate said no',
                                              call_s=.001))
    assert response == (False, 'gate said no')   # the gate's own answer, verbatim


@pytest.mark.parametrize('frame', [dict(id=99, outcome='answered', success=True, message='', call_s=0.),
                                   dict(id='1', outcome='answered', success=True, message='', call_s=0.),
                                   dict(id=1, outcome='maybe', success=True, message='', call_s=0.),
                                   dict(id=1, outcome='answered', success='true', message='', call_s=0.),
                                   dict(id=1, outcome='answered', success=True, message=None, call_s=0.)])
def test_ledger_protocol_violations(frame):
    ledger = B.Ledger('yield')
    rid, _ = ledger.admit(0., True, YIELD)
    ledger.track(rid, 0., True, 'h')
    with pytest.raises(B.ProtocolError):
        ledger.answer(.1, frame)


def test_ledger_repeated_answer_and_expiry():
    ledger = B.Ledger('yield')
    rid, _ = ledger.admit(0., False, YIELD)
    ledger.track(rid, 0., False, 'h')
    ledger.answer(.1, dict(id=rid, outcome='answered', success=True, message='', call_s=.001))
    with pytest.raises(B.ProtocolError):
        ledger.answer(.2, dict(id=rid, outcome='answered', success=True, message='', call_s=.001))
    rid, _ = ledger.admit(1., False, YIELD)
    ledger.track(rid, 1., False, 'h')
    assert ledger.expire(1. + B.R_ANSWER_WAIT_S - .1) == []
    assert ledger.expire(1. + B.R_ANSWER_WAIT_S + .1) == [rid]
    # A late gate answer after expiry is recorded, never answered (the release stays unconfirmed).
    header, response, record = ledger.answer(9., dict(id=rid, outcome='answered', success=True, message='', call_s=6.))
    assert header is None and response is None and record['outcome'] == 'late_answered'
    assert ledger.counts['late_answers'] == 1


# ------------------------------------------------------------------------- vehicle half (BRIDGE-V)
SERVER = dict(node='/control/vehicle_cmd_gate', participant='aa', request_reader='1', reply_writer='2')


def armed_half(key='yield', now=0.):
    half = B.VehicleHalf(key)
    half.on_arm(now, dict(epoch=1, source=key, run='r', gate_server=SERVER), dict(SERVER))
    assert half.state == 'ARMED'
    return half


def request(stop=False, source=YIELD, t_r=10., epoch=1, rid=1):
    return dict(id=rid, epoch=epoch, stop=stop, request_source=source, t_r=t_r)


def test_vehicle_half_calls_only_when_armed_fresh_and_unchanged():
    half = B.VehicleHalf('yield')
    assert 'not armed' in half.decide(10., request(), SERVER, True)
    half = armed_half(now=10.)
    assert half.decide(10.05, request(t_r=10.), SERVER, True) == ''
    assert half.counts['calls'] == 1
    assert 'not ready' in half.decide(10.05, request(t_r=10.), SERVER, False)
    assert 'epoch' in half.decide(10.05, request(t_r=10., epoch=2), SERVER, True)
    assert half.state == 'ARMED'


def test_vehicle_half_refuses_delayed_requests():
    """A release delayed between BRIDGE-R and BRIDGE-V (e.g. BRIDGE-V frozen) is never sent late."""
    half = armed_half(now=10.)
    half.on_heartbeat(10.2, dict(epoch=1, t=10.2))
    assert 'older' in half.decide(10.2 + B.REQUEST_MAX_AGE_S + .01, request(t_r=10.2), SERVER, True)
    assert half.counts['calls'] == 0


def test_vehicle_half_after_disarm_or_heartbeat_loss_refuses_everything():
    half = armed_half(now=10.)
    half.on_disarm(dict(epoch=1, reason='relay stale'))
    assert half.state == 'FAULT'
    assert 'not armed' in half.decide(10.01, request(t_r=10.), SERVER, True)
    half = armed_half(now=10.)
    half.tick(10. + B.HEARTBEAT_STALE_S + .01, SERVER, .005)
    assert half.state == 'FAULT' and 'heartbeat' in half.fault
    assert 'not armed' in half.decide(11., request(t_r=11.), SERVER, True)
    half = armed_half(now=10.)
    assert 'heartbeat' in half.decide(10. + B.HEARTBEAT_STALE_S + .01, request(t_r=10.5), SERVER, True)
    assert half.state == 'FAULT'


def test_vehicle_half_gate_server_change_and_stalls():
    half = armed_half(now=10.)
    assert 'changed' in half.decide(10.01, request(t_r=10.), dict(SERVER, request_reader='9'), True)
    assert half.state == 'FAULT'
    half = armed_half(now=10.)
    half.tick(10.01, None, .005)
    assert half.state == 'FAULT'
    half = armed_half(now=10.)
    half.tick(10.01, SERVER, B.STALL_S + .1)
    assert half.state == 'FAULT' and 'stalled' in half.fault


@pytest.mark.parametrize('key', ['yield', 'watchdog'])
def test_vehicle_half_refuses_every_other_source_independently(key):
    own = B.SOURCES[key].request_source
    for spelling in SPELLINGS + [None, 3]:
        if spelling == own:
            continue
        half = armed_half(key, now=10.)
        assert half.decide(10.01, request(source=spelling, t_r=10.), SERVER, True), spelling
        assert half.counts['calls'] == 0 and half.state == 'FAULT'


def test_vehicle_half_arm_rules():
    half = B.VehicleHalf('yield')
    half.on_arm(0., dict(epoch=1, source='watchdog', run='r', gate_server=SERVER), SERVER)
    assert half.state == 'FAULT'
    half = B.VehicleHalf('yield')
    half.on_arm(0., dict(epoch=1, source='yield', run='r', gate_server=SERVER), dict(SERVER, participant='bb'))
    assert half.state == 'FAULT'
    half = B.VehicleHalf('yield')
    half.on_arm(0., dict(epoch=1, source='yield', run='r', gate_server=SERVER), None)
    assert half.state == 'FAULT'
    half = armed_half()
    half.on_arm(0., dict(epoch=2, source='yield', run='r', gate_server=SERVER), SERVER)
    assert half.state == 'FAULT'
    half = armed_half()
    half.on_heartbeat(.1, dict(epoch=2, t=.1))
    assert half.state == 'FAULT'


def test_neither_bridge_can_touch_the_other_source():
    for key, other in (('yield', 'watchdog'), ('watchdog', 'yield')):
        foreign = B.SOURCES[other].request_source
        assert B.Ledger(key).admit(0., False, foreign)[0] is None
        assert armed_half(key, now=0.).decide(.01, request(source=foreign, t_r=0.), SERVER, True)


# ------------------------------------------------------------------------- source constraints
def test_vehicle_half_endpoints_and_exit_paths():
    src = inspect.getsource(VB.run_vehicle)
    assert src.count('node.create_client(') == 1 and 'create_client(SetStop, B.GATE_SERVICE)' in src
    assert 'create_subscription(self' not in src.replace('def create_subscription(self, *_a, **_k)', '')
    # The only gate request is built from a forwarded REQUEST frame, with the bridge's fixed source.
    assert src.count('call_async(') == 1
    assert "request.stop, request.request_source = frame['stop'], B.SOURCES[source].request_source" in src
    finally_block = src[src.rindex('finally:'):]
    assert 'call_async' not in finally_block and 'SetStop.Request' not in finally_block
    assert 'stop=False' not in src and 'stop = False' not in src


def test_replica_half_has_no_client_and_never_originates():
    src = inspect.getsource(VB.run_replica)
    assert 'call_async' not in src and 'SetStop.Request()' not in src
    assert re.search(r'def create_client\(self.*\n\s+raise PermissionError', src)
    finally_block = src[src.rindex('finally:'):]
    assert 'REQUEST' not in finally_block and 'send_a' not in finally_block
    # Disarming sends DISARM only; it never forwards a release.
    disarm = src[src.index('def disarm'):src.index('def arm_now')]
    assert 'B.REQUEST' not in disarm


def test_replica_services_are_per_source_and_distinct():
    names = {B.replica_service(k) for k in B.SOURCES}
    assert len(names) == 2 and B.GATE_SERVICE not in names
    assert all(n.startswith('/v2x_vehicle_test/stop_bridge/') for n in names)


def test_vehicle_half_queued_heartbeats_do_not_look_fresh():
    """BRIDGE-V frozen for 2 s: the heartbeats it reads on resuming were SENT before the freeze."""
    half = armed_half(now=10.)
    half.on_heartbeat(12., dict(epoch=1, t=10.1))
    assert 'heartbeat' in half.decide(12., request(t_r=11.9), SERVER, True)
    assert half.state == 'FAULT'
    half = armed_half(now=10.)
    half.on_heartbeat(12., dict(epoch=1, t=10.1))
    half.tick(12., SERVER, .005)
    assert half.state == 'FAULT'
    for bad in (11., float('nan'), 'x', True, None):
        half = armed_half(now=10.)
        half.on_heartbeat(10.1, dict(epoch=1, t=bad))
        assert half.state == 'FAULT', bad


def test_child_roles_check_a_stall_before_any_queued_frame():
    src = inspect.getsource(VB.run_vehicle)
    loop = src[src.index('while rclpy.ok():'):]
    assert loop.index('if gap > B.STALL_S:') < loop.index('frames.get_nowait()')
    src = inspect.getsource(VB.run_replica)
    loop = src[src.index('while rclpy.ok():'):]
    assert loop.index('if gap > B.STALL_S:') < loop.index('frames.get_nowait()') < loop.index('service_take_request')
