from dataclasses import asdict, replace
from pathlib import Path
from types import SimpleNamespace
import json
import threading
import pytest
import yaml
from ament_index_python.packages import get_package_share_directory
from vehicle_test_tools.configuration import AlgorithmConfiguration
from vehicle_test_tools.shadow import ShadowAlgorithm
from vehicle_test_tools.delivery import OperatingProfile, ActiveVehicleDelivery, ShadowDelivery
from vehicle_test_tools.model import Config


@pytest.fixture
def production_profile():
    # 05ccd09 retired vehicle_ev_classifier.yaml into vehicle_in_lane_stop.yaml (same values,
    # lateral off); use whichever the installed algorithm provides.
    root = Path(get_package_share_directory('cuip_v2x_emergency_yield'))/'config'
    legacy = root/'vehicle_ev_classifier.yaml'
    return legacy if legacy.exists() else root/'vehicle_in_lane_stop.yaml'


def test_production_config_objects_match_actual_node_parameter_mapping(production_profile, monkeypatch):
    # Run the production mixin's configuration builder without constructing any
    # ROS node, publishers, clients or background clock thread.
    from cuip_v2x_emergency_yield.ev_node import EvNodeMixin
    c = AlgorithmConfiguration(production_profile)
    holder = SimpleNamespace(p=dict(c.p), host_clock_loop=lambda: None)
    holder.declare_parameter = lambda key, default=None, **kw: SimpleNamespace(value=holder.p.get(key, default))
    with monkeypatch.context() as patch:
        patch.setattr(threading.Thread, 'start', lambda self: None)
        EvNodeMixin.declare_ev_parameters(holder)
    actual = ShadowAlgorithm(c).coordinator
    for name in ('c', 'time_config', 'cls_config', 'trigger_config', 'follow_config',
                 'settle_config', 'input_config', 'mo_config'):
        assert asdict(getattr(actual, name)) == asdict(getattr(holder.ev, name)), name
    report = c.report()
    assert report['unsupported']['execute_actions']['value'] is True
    assert report['differences']['execute_actions'] is False
    assert set(report['applied']) | set(report['unsupported']) >= set(c.supplied)
    assert not c.trigger.oncoming_enabled and not c.move_over.enabled
    assert not c.permits(0xf0000001)
    assert AlgorithmConfiguration(production_profile, allow_test_stations=True).permits(0xf0000001)


@pytest.mark.parametrize('contents', [
    '/**: {ros__parameters: {max_tracks: 1, max_tracks: 2}}',
    '/**: {ros__parameters: {input: {primary: bsm}, input.primary: srm}}',
    '/unrelated: {ros__parameters: {max_tracks: 1}}',
    '/**: {ros__parameters: {max_tracks: 0}}',
    '/**: {ros__parameters: {move_over: {enabled: "false"}}}',
    '/**: {ros__parameters: {trigger_time_in_lane_s: .nan}}',
])
def test_bad_or_ambiguous_yaml_rejected(contents, tmp_path):
    path = tmp_path/'params.yaml'
    path.write_text(contents)
    with pytest.raises((ValueError, TypeError)):
        AlgorithmConfiguration(path)


def test_selector_precedence_and_unknown_report(tmp_path):
    path = tmp_path/'params.yaml'
    path.write_text('/**: {ros__parameters: {max_tracks: 4}}\n/emergency_yield: {ros__parameters: {max_tracks: 2, novel: 7}}')
    c = AlgorithmConfiguration(path)
    assert c.coordinator.max_tracks == 2
    assert c.report()['unsupported']['novel']['value'] == 7
    assert len(c.report()['sha256']) == 64


def test_production_confirmation_and_station_filter_are_effective(production_profile, world, ego, tmp_path):
    from test_model import engine
    p = yaml.safe_load(production_profile.read_text())
    p['/**']['ros__parameters'].update(monitored_station_ids=[], host_clock_check='assume_synced', yield_confirmation_s=2.)
    file = tmp_path/'params.yaml'
    file.write_text(yaml.safe_dump(p))
    a = ShadowAlgorithm(AlgorithmConfiguration(file))
    e, output, _ = engine(Config(gap_m=100.), world, ego, evaluate=a)
    for i in range(20):
        now = 10+i*.11
        e.lease(e.config.station_id, now)
        e.tick(replace(ego, receipt=now), now, 1800000000+i*.11)
    assert a.yield_policy.c.yield_confirmation_s == 2.
    assert output[-1][1]['algorithm']['coordinator_state'] == 'MONITORING'


def test_profiles_cannot_enable_vehicle_delivery():
    for mode in ('shadow', 'simulation-validation'):
        OperatingProfile(mode).require_enabled()
    with pytest.raises(PermissionError, match='disabled'):
        OperatingProfile('active-closed-course').require_enabled()
    with pytest.raises(PermissionError):
        ActiveVehicleDelivery(object(), authorized=True, safety_review=True, emergency_stop=True)
    with pytest.raises(ValueError):
        Config(operating_mode='active-closed-course').validate()


def test_fault_delivery_queue_cancel_and_explicit_effects():
    received = []
    d = ShadowDelivery({'srm': received.append}, 'delayed')
    d.send({'srm': {'test': 1}}, dict(count=1, elapsed_s=0., utc=1800000000.), 10.)
    assert not received
    d.clear()
    d.flush(11.)
    assert not received
    d = ShadowDelivery({'srm': received.append}, 'duplicates')
    d.send({'srm': {'test': 1}}, dict(count=1, elapsed_s=0., utc=1800000000.), 10.)
    d.flush(10.03)
    assert len(received) == 2 and received[0] == received[1]


def test_visualization_keeps_live_context_separate(world, ego):
    from builtin_interfaces.msg import Time
    from vehicle_test_tools.visualization import map_markers, context_markers
    from visualization_msgs.msg import Marker
    markers = map_markers(world, Time())
    assert {m.ns for m in markers.markers} >= {'LIVE_LANELET_MAP', 'LIVE_ACTIVE_ROUTE'}
    pose = context_markers(world, ego, Time()).markers[-1]
    assert pose.ns == 'LIVE_EGO_POSE' and pose.header.frame_id == 'map'
    assert pose.pose.position.x == ego.x and pose.lifetime.sec == 1


def test_evaluator_has_no_generator_shortcut():
    import ast
    import vehicle_test_tools.backend as b
    import vehicle_test_tools.evaluator as e
    backend = Path(b.__file__).read_text()
    assert 'ShadowAlgorithm' not in backend
    calls = [node for node in ast.walk(ast.parse(Path(e.__file__).read_text())) if isinstance(node, ast.Call)]
    assert not any(isinstance(c.func, ast.Attribute) and c.func.attr == '__call__' for c in calls)
    assert 'self.algorithm.ingest_text(source, msg.data' in Path(e.__file__).read_text()
