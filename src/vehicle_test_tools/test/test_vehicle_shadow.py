"""Physical-vehicle SHADOW integration: contract, relay framing, delivery gates (no vehicle).

ROS contexts here use only reserved localhost test domains 150..153.
"""
import io
import json
import os
import threading
import time
from pathlib import Path
from types import SimpleNamespace as NS

import pytest
import yaml
from rclpy.context import Context
from std_msgs.msg import String
from fake_srm_generator.srm_builder import build_srm
from fake_srm_generator.bsm_builder import build_bsm

from vehicle_test_tools import vehicle_shadow as V
from vehicle_test_tools import vehicle_context_relay as R
from vehicle_test_tools.vehicle_shadow_delivery import (
    VehicleShadowDelivery, VehicleShadowSink, validate_environment)
from vehicle_test_tools.backend import arguments


# ------------------------------------------------------------------------- contract

def test_domains_require_three_distinct_with_reserved_test_domains():
    assert V.domains(5, 192, 191) == (5, 192, 191)
    for bad in [(5, 5, 191), (5, 192, 192), (192, 192, 191), (5, 100, 191), (5, 192, 0), (5, 233, 191),
                ('5', 192, 191), (5, 192.0, 191), (-1, 192, 191)]:
        with pytest.raises(ValueError):
            V.domains(*bad)


@pytest.mark.parametrize('value', [0, 5, 0xefffffff, 0x100000000, 'x'])
def test_only_reserved_synthetic_station(value):
    with pytest.raises((ValueError, TypeError)):
        V.station_id(value)


def test_shipped_test_input_matches_pinned_production_profile():
    path, digest = V.verify_test_input()
    params = yaml.safe_load(path.read_text())['/**']['ros__parameters']
    assert params['srm_topic'] == V.TARGETS['srm'] and params['bsm_topic'] == V.TARGETS['bsm']
    assert params['station_id'] == V.DEFAULT_STATION and params['monitored_station_ids'] == [V.DEFAULT_STATION]
    assert params['deployment_profile'] == 'shadow' and params['execute_actions'] is False
    assert len(digest) == 64


def _write(tmp_path, name, params):
    path = tmp_path/name
    path.write_text(yaml.safe_dump({'/**': {'ros__parameters': params}}))
    return path


@pytest.mark.parametrize('change', [
    dict(execute_actions=True), dict(deployment_profile='in_lane_stop'), dict(srm_topic='/v2x/srm'),
    dict(bsm_topic='/v2x/bsm'), dict(station_id=V.DEFAULT_STATION+1), dict(monitored_station_ids=[]),
    dict(stop_hold_s=99.), dict(extra_key=1)])
def test_test_input_mismatch_fails_closed(tmp_path, change):
    params = yaml.safe_load(V.test_input_path().read_text())['/**']['ros__parameters']
    params.update(change)
    with pytest.raises(ValueError):
        V.verify_test_input(_write(tmp_path, 'test.yaml', params))


def test_unreviewed_production_profile_fails_closed(tmp_path):
    production = V.production_profile_path()
    altered = tmp_path/'vehicle_shadow.yaml'
    altered.write_bytes(production.read_bytes()+b'\n# edited\n')
    with pytest.raises(ValueError, match='not the reviewed'):
        V.verify_test_input(V.test_input_path(), altered)


def passive_status(**change):
    status = dict(execution_mode='shadow', deployment_profile='shadow', execute_actions=False,
                  ev_classifier=dict(bsm_topic=V.TARGETS['bsm']),
                  action_authority=dict(granted=[], violation_count=0, execute_actions=False))
    status.update(change)
    return status


def test_coordinator_status_accepts_only_passive_shadow():
    assert V.coordinator_status_error(passive_status(), .1) == ''
    bad = [
        (passive_status(), None), (passive_status(), 1.5), (passive_status(), float('nan')), ({}, .1),
        ({'error': 'x'}, .1), (passive_status(execution_mode='active'), .1),
        (passive_status(deployment_profile='in_lane_stop'), .1), (passive_status(execute_actions=True), .1),
        (passive_status(action_authority=dict(granted=['set_stop'], violation_count=0, execute_actions=False)), .1),
        (passive_status(action_authority=dict(granted=[], violation_count=1, execute_actions=False)), .1),
        (passive_status(action_authority=dict(granted=[], violation_count=0, execute_actions=True)), .1),
        (passive_status(ev_classifier=dict(bsm_topic='/v2x/bsm')), .1),
        (passive_status(ev_classifier=None), .1)]
    for status, age in bad:
        assert V.coordinator_status_error(status, age), (status, age)


def test_relay_status_requires_fresh_matching_ok_status():
    good = dict(ok=True, vehicle_domain=104, replica_domain=192)
    assert V.relay_status_error(good, .2, 104, 192) == ''
    assert V.relay_status_error(None, .2, 104, 192)
    assert V.relay_status_error(good, 1.2, 104, 192)
    assert V.relay_status_error(dict(good, vehicle_domain=5), .2, 104, 192)
    assert V.relay_status_error(dict(good, replica_domain=193), .2, 104, 192)
    assert 'tap stale' in V.relay_status_error(dict(good, ok=False, error='tap stale'), .2, 104, 192)


# ------------------------------------------------------------------- replica graph

class FakeGraph:
    """Read-only graph API with an approved replica inventory that tests then perturb."""
    def __init__(self):
        S, P_ = 'std_msgs/msg/String', {}
        self.nodes = {'emergency_yield': dict(pubs=set(V.COORDINATOR_PUBLISHERS), subs=set(V.TARGETS.values()) |
                                              set(V.CONTEXT_TOPICS), clients=[], services=['/emergency_yield/x']),
                      'emergency_yield_supervisor': dict(pubs=set(V.SUPERVISOR_PUBLISHERS), subs=set(), clients=[],
                                                         services=[]),
                      V.MIRROR_NODE: dict(pubs=set(V.CONTEXT_TOPICS) | {V.RELAY_STATUS}, subs=set(), clients=[],
                                          services=[]),
                      V.SINK_NODE: dict(pubs=set(V.TARGETS.values()), subs={V.RELAY_STATUS}, clients=[], services=[]),
                      'vehicle_test_live_reader': dict(pubs=set(), subs={'/v2x/emergency_yield/status'}, clients=[],
                                                       services=[])}
        self.types = P_
        self.string = S

    def get_node_names_and_namespaces(self):
        return [(n, '/') for n in self.nodes]

    def get_publisher_names_and_types_by_node(self, name, _ns):
        return [(t, ['x']) for t in self.nodes[name]['pubs']]

    def get_client_names_and_types_by_node(self, name, _ns):
        return [(c, ['x']) for c in self.nodes[name]['clients']]

    def get_service_names_and_types_by_node(self, name, _ns):
        return [(s, ['x']) for s in self.nodes[name]['services']]

    def get_service_names_and_types(self):
        return [(s, ['x']) for n in self.nodes.values() for s in n['services']]

    def _endpoints(self, key, topic):
        return [NS(node_name=n, topic_type=self.types.get((n, topic), self.string))
                for n, value in self.nodes.items() if topic in value[key]]

    def get_publishers_info_by_topic(self, topic):
        return self._endpoints('pubs', topic)

    def get_subscriptions_info_by_topic(self, topic):
        return self._endpoints('subs', topic)


def node(**value):
    return dict(dict(pubs=set(), subs=set(), clients=[], services=[]), **value)


PROBLEMS = {
    'unexpected_subscriber': lambda g: g.nodes['vehicle_test_live_reader']['subs'].add(V.TARGETS['srm']),
    'unknown_subscriber_node': lambda g: g.nodes.__setitem__('radio_bridge', node(subs={V.TARGETS['bsm']})),
    'second_coordinator': lambda g: g.nodes.__setitem__('emergency_yield_2', node()),
    'competing_publisher': lambda g: g.nodes['emergency_yield']['pubs'].add(V.TARGETS['srm']),
    'wrong_type_publisher': lambda g: g.types.__setitem__((V.SINK_NODE, V.TARGETS['bsm']), 'std_msgs/msg/Int32'),
    'set_stop_service': lambda g: g.nodes['emergency_yield']['services'].append('/control/vehicle_cmd_gate/set_stop'),
    'coordinator_client': lambda g: g.nodes['emergency_yield']['clients'].append('/control/vehicle_cmd_gate/set_stop'),
    'sink_client': lambda g: g.nodes[V.SINK_NODE]['clients'].append('/x'),
    'mirror_service': lambda g: g.nodes[V.MIRROR_NODE]['services'].append('/x'),
    'control_publisher': lambda g: g.nodes['emergency_yield']['pubs'].add('/planning/scenario_planning/max_velocity_candidates'),
    'operational_srm_subscriber': lambda g: g.nodes['emergency_yield']['subs'].add('/v2x/srm'),
    'operational_bsm_publisher': lambda g: g.nodes[V.SINK_NODE]['pubs'].add('/v2x/bsm'),
    'context_second_source': lambda g: g.nodes['emergency_yield_supervisor']['pubs'].add('/api/operation_mode/state'),
    'context_missing': lambda g: g.nodes[V.MIRROR_NODE]['pubs'].discard('/control/vehicle_cmd_gate/is_stopped'),
    'sink_missing': lambda g: g.nodes.pop(V.SINK_NODE),
    'mirror_missing': lambda g: g.nodes.pop(V.MIRROR_NODE),
    'coordinator_unsubscribed': lambda g: g.nodes['emergency_yield']['subs'].discard(V.TARGETS['srm']),
    'autoware_node_in_replica': lambda g: g.nodes.__setitem__('vehicle_cmd_gate', node()),
}


def test_approved_replica_graph_and_observers_pass():
    graph = FakeGraph()
    assert V.replica_graph_error(graph) == ''
    graph.nodes['_ros2cli_12345'] = node()
    graph.nodes['launch_ros_4242'] = node()
    assert V.replica_graph_error(graph) == ''
    assert V.replica_graph_error(graph, passive_status(), .1) == ''
    assert V.replica_graph_error(graph, passive_status(execute_actions=True), .1)


@pytest.mark.parametrize('problem', sorted(PROBLEMS))
def test_replica_graph_fails_closed(problem):
    graph = FakeGraph()
    PROBLEMS[problem](graph)
    assert V.replica_graph_error(graph), problem


# ------------------------------------------------------------------------ framing

def test_relay_frames_round_trip_and_reject_corruption():
    stream = io.BytesIO(R.frame(R.DATA, 7, b'abc') + R.frame(R.STATUS, 0, b'{}'))
    assert R.read_frame(stream) == (R.DATA, 7, b'abc')
    assert R.read_frame(stream) == (R.STATUS, 0, b'{}')
    with pytest.raises(EOFError):
        R.read_frame(stream)
    corrupt = [b'XXXX' + R.frame(R.DATA, 0, b'a')[4:],
               R.HEADER.pack(R.MAGIC, 9, 0, 0),
               R.HEADER.pack(R.MAGIC, R.DATA, len(V.CONTEXT), 0),
               R.HEADER.pack(R.MAGIC, R.DATA, 0, R.MAX_FRAME+1)]
    for data in corrupt:
        with pytest.raises(ValueError):
            R.read_frame(io.BytesIO(data))
    with pytest.raises(EOFError):
        R.read_frame(io.BytesIO(R.frame(R.DATA, 0, b'abcdef')[:-2]))
    with pytest.raises(ValueError):
        R.frame(R.DATA, 0, b'x'*(R.MAX_FRAME+1))


def test_relay_context_is_the_coordinator_input_set():
    assert [t for t, _, _ in V.CONTEXT][7] == '/control/vehicle_cmd_gate/is_stopped'
    assert not set(V.CONTEXT_TOPICS) & set(V.CONTROL_TOPICS) and not set(V.CONTEXT_TOPICS) & set(V.OPERATIONAL_OBSERVATIONS)


def test_relay_refuses_wrong_environment(monkeypatch):
    for bad in (['--vehicle-domain', '5', '--replica-domain', '5'], ['--vehicle-domain', '5', '--replica-domain', '100'],
                ['--vehicle-domain', '191']):
        with pytest.raises(ValueError):
            R.arguments(bad)
    monkeypatch.setenv('ROS_DOMAIN_ID', '5')
    with pytest.raises(SystemExit, match='differs'):
        R.main(['--vehicle-domain', '104'])
    with pytest.raises(SystemExit, match='differs'):
        R.run_tap(104, io.BytesIO())
    monkeypatch.setenv('ROS_DOMAIN_ID', '192')
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.setenv('CYCLONEDDS_URI', 'file:///x.xml')
    with pytest.raises(SystemExit, match='mirror'):
        R.run_mirror(104, 192, 191, io.BytesIO())
    monkeypatch.delenv('CYCLONEDDS_URI')
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '0')
    with pytest.raises(SystemExit, match='mirror'):
        R.run_mirror(104, 192, 191, io.BytesIO())
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.setenv('ROS_DOMAIN_ID', '5')
    with pytest.raises(SystemExit, match='mirror'):
        R.run_mirror(5, 192, 191, io.BytesIO())


@pytest.fixture
def ctx():
    context = Context()
    context.init(args=[], domain_id=150)
    yield context
    context.try_shutdown()


def test_passive_tap_node_owns_no_endpoint(ctx):
    from rclpy.node import Node
    from nav_msgs.msg import Odometry
    tap = R.passive_node_class()('_vehicle_test_context_tap_1', context=ctx, enable_rosout=False,
                                 start_parameter_services=False, use_global_arguments=False)
    observer = Node('observer', context=ctx, enable_rosout=False, start_parameter_services=False)
    try:
        tap.create_publisher(String, '/control/command/control_cmd', 10).publish(String())  # inert
        with pytest.raises(PermissionError):
            tap.create_client(String, '/control/vehicle_cmd_gate/set_stop')
        with pytest.raises(PermissionError):
            tap.create_service(String, '/x', lambda *_: None)
        with pytest.raises(PermissionError):
            tap.create_subscription(String, '/v2x/srm', lambda _m: None, 10)
        tap.create_subscription(Odometry, '/localization/kinematic_state', lambda _m: None, R.qos(False), raw=True)
        deadline = time.monotonic()+3.
        while time.monotonic() < deadline and not observer.get_subscriptions_info_by_topic('/localization/kinematic_state'):
            time.sleep(.05)
        assert [e.node_name for e in observer.get_subscriptions_info_by_topic('/localization/kinematic_state')] == \
            ['_vehicle_test_context_tap_1']
        assert tap.get_publisher_names_and_types_by_node('_vehicle_test_context_tap_1', '/') == []
        assert tap.get_service_names_and_types_by_node('_vehicle_test_context_tap_1', '/') == []
        assert not [e for e in observer.get_publishers_info_by_topic('/parameter_events')
                    if e.node_name.startswith('_vehicle_test_context_tap')]
    finally:
        tap.destroy_node()
        observer.destroy_node()


# ------------------------------------------------------------------------ delivery

def test_delivery_environment_and_backend_arguments(monkeypatch):
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.delenv('CYCLONEDDS_URI', raising=False)
    validate_environment(104, 192, 191)
    with pytest.raises(ValueError):
        validate_environment(192, 192, 191)
    monkeypatch.setenv('CYCLONEDDS_URI', 'file:///vehicle.xml')
    with pytest.raises(PermissionError):
        validate_environment(104, 192, 191)
    monkeypatch.delenv('CYCLONEDDS_URI')
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '0')
    with pytest.raises(PermissionError):
        validate_environment(104, 192, 191)
    params = str(V.test_input_path())
    good = ['--mode', 'shadow', '--live-domain', '192', '--shadow-domain', '191', '--params-file', params,
            '--vehicle-shadow-delivery', '--vehicle-domain', '5', '--station-id', '0xf0000001']
    assert arguments(good).vehicle_domain == 5
    refused = [
        good + ['--simulator-delivery'],
        [a for a in good if a not in ('--vehicle-domain', '5')],
        good[:-2] + ['--station-id', '0x1234'],
        ['--mode', 'shadow', '--live-domain', '5', '--shadow-domain', '191', '--params-file', params,
         '--vehicle-shadow-delivery', '--vehicle-domain', '5', '--station-id', '0xf0000001'],
        good + ['--fault-profile', 'stale'],
        ['--mode', 'shadow', '--live-domain', '192', '--shadow-domain', '191', '--vehicle-domain', '5'],
        [a if a != 'shadow' else 'simulation-validation' for a in good],
    ]
    for argv in refused:
        with pytest.raises((ValueError, PermissionError, SystemExit)):
            arguments(argv)


@pytest.mark.parametrize('source', ['srm', 'bsm'])
def test_delivery_forwards_exact_current_reserved_station_only(source):
    now = time.time()
    messages = []
    backend = NS(lock=threading.RLock(), engine=NS(state='RUNNING', isolation_error=''),
                 started_utc=now-.1, shutting_down=False)
    delivery = VehicleShadowDelivery.__new__(VehicleShadowDelivery)
    delivery.backend, delivery.station = backend, V.DEFAULT_STATION
    delivery.sent, delivery.rejected = dict(srm=0, bsm=0), 0
    gate = ['']
    delivery.check = lambda: gate[0]
    delivery.sink = NS(outputs={source: NS(publish=lambda msg: messages.append(msg.data))})

    def payload(station=V.DEFAULT_STATION, timestamp=None):
        kw = dict(lat=35., lon=-85., station_id=station, source_utc=time.time() if timestamp is None else timestamp,
                  heading_deg=90., speed_mps=15.)
        return String(data=json.dumps(build_srm(**kw) if source == 'srm' else build_bsm(**kw), indent=2))
    msg = payload()
    delivery.receive(source, msg)
    assert messages == [msg.data]
    delivery.receive(source, payload(station=V.DEFAULT_STATION+1))      # wrong reserved station
    delivery.receive(source, payload(station=1234))                       # operational-range station
    delivery.receive(source, payload(timestamp=now-2.))                   # stale / earlier session
    delivery.receive(source, payload(timestamp=time.time()+5.))           # future
    delivery.receive(source, String(data='{'))
    assert len(messages) == 1 and delivery.rejected == 5
    gate[0] = 'Unapproved replica-domain nodes: radio_bridge'             # isolation lost
    delivery.receive(source, payload())
    gate[0] = ''
    backend.engine.isolation_error = 'Relay stale'
    delivery.receive(source, payload())
    backend.engine.isolation_error = ''
    backend.engine.state = 'COMPLETED'                                    # cancelled / finished
    delivery.receive(source, payload())
    assert len(messages) == 1


def test_delivery_check_requires_heartbeat_and_single_source():
    now = time.monotonic()
    snapshot = [None, None, {'algorithm': passive_status()}, {'algorithm': now, 'heartbeat': now}, None]
    pubs = {'srm': [NS(node_name='vehicle_test_backend')], 'bsm': [NS(node_name='vehicle_test_backend')]}
    backend = NS(ingress=NS(snapshot=lambda: snapshot), get_name=lambda: 'vehicle_test_backend',
                 get_publishers_info_by_topic=lambda t: pubs['srm' if t.endswith('srm') else 'bsm'])
    delivery = VehicleShadowDelivery.__new__(VehicleShadowDelivery)
    delivery.backend, delivery.checked, delivery.error = backend, -float('inf'), 'init'
    delivery.sink = NS(check=lambda status, age: V.coordinator_status_error(status, age))
    assert delivery.check() == ''
    delivery.checked = -float('inf')
    snapshot[3] = {'algorithm': now, 'heartbeat': now-2.}
    assert 'heartbeat' in delivery.check()
    snapshot[3] = {'algorithm': time.monotonic(), 'heartbeat': time.monotonic()}
    pubs['srm'].append(NS(node_name='intruder'))
    delivery.checked = -float('inf')
    assert 'Source' in delivery.check()


def test_sink_owns_only_the_two_dedicated_publishers(monkeypatch):
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    context = Context()
    context.init(args=[], domain_id=151)
    sink = VehicleShadowSink(context, 104)
    try:
        topics = {t for t, _ in sink.get_publisher_names_and_types_by_node(V.SINK_NODE, '/')}
        assert topics <= set(V.TARGETS.values())
        for topic in ('/v2x/srm', '/v2x/bsm', '/control/command/control_cmd', '/diagnostics'):
            with pytest.raises(PermissionError):
                sink.create_publisher(String, topic, 10)
        with pytest.raises(PermissionError):
            sink.create_client(String, '/control/vehicle_cmd_gate/set_stop')
        with pytest.raises(PermissionError):
            sink.create_subscription(String, '/v2x/srm', lambda _m: None, 10)
        assert 'relay status unavailable' in sink.check()   # no relay: nothing is forwarded
    finally:
        sink.destroy_node()
        context.try_shutdown()


# --------------------------------------------- one-way relay, environment, scripts

def test_relay_is_one_way_by_construction():
    import inspect
    tap, supervisor = inspect.getsource(R.run_tap), inspect.getsource(R.main)
    assert 'stdin' not in tap and '.read(' not in tap and 'create_publisher' not in tap.replace('Inert', '')
    assert "['--role', 'tap'], env=tap_env, stdin=subprocess.DEVNULL" in supervisor
    assert 'stdout=subprocess.DEVNULL' in supervisor.split("['--role', 'mirror']")[1]
    src = inspect.getsource(R.run_mirror)   # the mirror has no subscription of any kind
    assert "raise PermissionError('mirror: no subscriptions')" in src


def test_test_domain_children_never_inherit_the_vehicle_dds_file(monkeypatch):
    monkeypatch.setenv('CYCLONEDDS_URI', 'file:///etc/vehicle/cyclonedds.xml')
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '0')
    monkeypatch.setenv('ROS_DOMAIN_ID', '5')
    env = R.test_domain_env(192)
    assert 'CYCLONEDDS_URI' not in env and env['ROS_LOCALHOST_ONLY'] == '1' and env['ROS_DOMAIN_ID'] == '192'
    assert os.environ['CYCLONEDDS_URI']   # the caller's environment is not edited
    for argv in (['--role', 'probe', '--probe-domain', '5', '--vehicle-domain', '0'],
                 ['--role', 'probe', '--vehicle-domain', '0']):
        with pytest.raises(ValueError):
            R.arguments(argv)
    monkeypatch.setenv('ROS_DOMAIN_ID', '192')
    with pytest.raises(SystemExit, match='probe'):   # a probe with the vehicle file refuses
        R.run_probe(192, 0., io.StringIO())


SCRIPTS = Path(__file__).resolve().parents[3]/'tools'/'vehicle_test_panel'


@pytest.mark.parametrize('script,args,domain', [
    ('run_vehicle_shadow_coordinator.sh', ['5', 'pacifica_vehicle'], '192'),
    ('run_vehicle_shadow_backend.sh', ['5'], '191'),
    ('run_vehicle_shadow_panel.sh', [], '191')])
def test_scripts_set_localhost_test_domain_without_vehicle_dds_file(tmp_path, script, args, domain):
    """Run each script from a simulated vehicle shell with a stub `ros2` that records its view."""
    import subprocess
    stub = tmp_path/'bin'
    stub.mkdir()
    (stub/'ros2').write_text('#!/bin/sh\n{ echo "ARGS=$*"; env; } > "$STUB_OUT"\n')
    (stub/'ros2').chmod(0o755)
    out = tmp_path/'seen.txt'
    env = dict(os.environ, PATH=f'{stub}:{os.environ["PATH"]}', STUB_OUT=str(out), ROS_DOMAIN_ID='5',
               ROS_LOCALHOST_ONLY='0', CYCLONEDDS_URI='file:///etc/vehicle/cyclonedds.xml')
    assert subprocess.run([str(SCRIPTS/script), *args], env=env, timeout=60).returncode == 0
    seen = dict(line.split('=', 1) for line in out.read_text().splitlines() if '=' in line)
    assert seen['ROS_DOMAIN_ID'] == domain and seen['ROS_LOCALHOST_ONLY'] == '1'
    assert 'CYCLONEDDS_URI' not in seen
    assert 'vehicle_domain:=5' in seen['ARGS'] or script == 'run_vehicle_shadow_panel.sh'
    if script != 'run_vehicle_shadow_panel.sh':
        assert 'replica_domain:=192' in seen['ARGS'] and 'shadow_domain:=191' in seen['ARGS']


def test_active_vehicle_delivery_stays_disabled():
    from vehicle_test_tools.delivery import ActiveVehicleDelivery
    with pytest.raises(PermissionError):
        ActiveVehicleDelivery()
    for mode in ('active-closed-course',):
        with pytest.raises(PermissionError):
            arguments(['--mode', mode, '--live-domain', '192', '--shadow-domain', '191',
                       '--params-file', str(V.test_input_path()), '--vehicle-shadow-delivery',
                       '--vehicle-domain', '5', '--station-id', '0xf0000001'])
