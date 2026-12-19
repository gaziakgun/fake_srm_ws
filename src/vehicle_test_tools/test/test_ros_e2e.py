"""Independent executables and real map serialization, localhost test domains only.

Uses the installed read-only map loader on domain 216 to construct a binary map.
No decoded World is injected into either the generator or evaluator processes.
"""
import json
import os
from pathlib import Path
import subprocess
import sys
import threading
import time
from xml.sax.saxutils import quoteattr

import pytest
import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from rclpy.action import ActionClient
from rclpy.context import Context
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.serialization import serialize_message, deserialize_message
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray
from autoware_map_msgs.msg import LaneletMapBin, MapProjectorInfo
from autoware_planning_msgs.msg import LaneletRoute, LaneletSegment, LaneletPrimitive
from fake_srm_interfaces.action import SimulateEmergencyApproach
from fake_srm_generator.projection import TmercProjection
from vehicle_test_tools.backend import LATCHED
from vehicle_test_tools.evaluator import OBSERVATION_QOS
from vehicle_test_tools import policy as P


def wait(predicate, seconds=10., detail=lambda: ''):
    deadline = time.monotonic()+seconds
    while time.monotonic() < deadline:
        if predicate():
            return
        time.sleep(.02)
    raise AssertionError('Timeout: '+str(detail()))


def result(future):
    wait(future.done)
    return future.result()


def stop(process):
    if process.poll() is None:
        process.terminate()
        try:
            process.wait(timeout=5.)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait(timeout=3.)


@pytest.fixture(scope='module')
def binary_context(tmp_path_factory):
    root = tmp_path_factory.mktemp('binary_context')
    os.environ['ROS_LOCALHOST_ONLY'] = '1'
    os.environ['RMW_IMPLEMENTATION'] = 'rmw_cyclonedds_cpp'
    os.environ.pop('CYCLONEDDS_URI', None)
    projection = TmercProjection('TransverseMercator', 'WGS84', 35., -85., 1.)
    nodes = []
    for ident, (x, y) in enumerate([(0., 1.5), (1000., 1.5), (0., -1.5), (1000., -1.5)], 10):
        lat, lon = projection.inverse(x, y)
        nodes.append(f'<node id="{ident}" lat="{lat:.12f}" lon="{lon:.12f}"><tag k="ele" v="0"/></node>')
    road = '<relation id="1"><member type="way" ref="20" role="left"/><member type="way" ref="21" role="right"/><tag k="type" v="lanelet"/><tag k="subtype" v="road"/><tag k="location" v="urban"/><tag k="one_way" v="yes"/><tag k="speed_limit" v="50"/></relation>'
    ways = ''.join(f'<way id="{ident}"><nd ref="{a}"/><nd ref="{b}"/><tag k="type" v="line_thin"/><tag k="subtype" v="dashed"/></way>' for ident,a,b in [(20,10,11),(21,12,13)])
    path = root/'straight.osm'
    path.write_text('<osm version="0.6">'+''.join(nodes)+ways+road+'</osm>')
    projector = MapProjectorInfo()
    projector.projector_type, projector.vertical_datum = 'TransverseMercator', 'WGS84'
    projector.map_origin.latitude, projector.map_origin.longitude = 35., -85.
    projector.scale_factor = 1.
    ctx = Context()
    ctx.init(args=[], domain_id=216)
    fixture = Node('binary_map_fixture', context=ctx, enable_rosout=False)
    maps = []
    fixture.create_subscription(LaneletMapBin, P.LIVE['map'], maps.append, LATCHED)
    pub = fixture.create_publisher(MapProjectorInfo, P.LIVE['projector'], LATCHED)
    projector_timer = fixture.create_timer(.2, lambda: pub.publish(projector))
    executor = MultiThreadedExecutor(context=ctx, num_threads=2)
    executor.add_node(fixture)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    env = dict(os.environ, ROS_DOMAIN_ID='216')
    executable = Path(get_package_prefix('autoware_map_loader'))/'lib/autoware_map_loader/autoware_lanelet2_map_loader'
    log = (root/'loader.log').open('w')
    process = subprocess.Popen([str(executable), '--ros-args', '-p', f'lanelet2_map_path:={path}',
        '-p', 'allow_unsupported_version:=true', '-p', 'center_line_resolution:=5.0', '-p', 'use_waypoints:=false'], env=env, stdout=log, stderr=log)
    try:
        wait(lambda: maps, detail=lambda: (root/'loader.log').read_text())
        data = serialize_message(maps[0])
        fixture.destroy_timer(projector_timer)
        stop(process)
        # Verify the real Python binding once here as well as inside both processes.
        import lanelet2
        from autoware_lanelet2_extension_python.utility import utilities
        assert 1 in utilities.fromBinMsg(maps[0]).laneletLayer
        profile = Path(get_package_share_directory('cuip_v2x_emergency_yield'))/'config/vehicle_ev_classifier.yaml'
        if not profile.exists():   # retired in 05ccd09 into vehicle_in_lane_stop.yaml (lateral off)
            profile = profile.with_name('vehicle_in_lane_stop.yaml')
        config = yaml.safe_load(profile.read_text())
        config['/**']['ros__parameters'].update(monitored_station_ids=[], host_clock_check='assume_synced')
        params = root/'production_algorithm_fixture.yaml'
        params.write_text(yaml.safe_dump(config))
        yield data, projector, params
    finally:
        stop(process)
        log.close()
        executor.shutdown(timeout_sec=3.)
        fixture.destroy_node()
        ctx.shutdown()


CASES = [(format, fault, mode)
         for mode in ('shadow', 'simulation-validation')
         for format, fault in [('srm', 'none'), ('bsm', 'none'), ('both', 'none'),
                               ('both', 'packet-loss'), ('both', 'delayed'), ('both', 'stale'),
                               ('both', 'duplicates'), ('both', 'malformed'), ('both', 'source-switching')]]


@pytest.mark.parametrize('format,fault,mode', CASES)
def test_independent_process_pipeline_and_faults(binary_context, tmp_path, format, fault, mode):
    data, projector, params = binary_context
    # Distinct domains per case avoid stale discovery from deliberately killed processes.
    case = CASES.index((format, fault, mode))
    live_id, shadow_id = 180+2*case, 181+2*case
    live, shadow = Context(), Context()
    live.init(args=[], domain_id=live_id)
    shadow.init(args=[], domain_id=shadow_id)
    fixture = Node('live_vehicle_fixture', context=live, enable_rosout=False)
    panel = Node('vehicle_test_panel', context=shadow, enable_rosout=False, start_parameter_services=False)
    observed, evaluation, contexts, maps, forbidden, observations = [], [], [], [], [], []
    virtual_markers = []
    from vehicle_test_tools.delivery import OperatingProfile
    profile = OperatingProfile(mode)
    for topic in (profile.srm, profile.bsm):
        panel.create_subscription(String, topic,
            lambda m, t=topic: observations.append((t, time.monotonic(), m.data)), OBSERVATION_QOS)
    panel.create_subscription(String, P.STATUS, lambda m: observed.append(json.loads(m.data)), LATCHED)
    panel.create_subscription(String, P.EVALUATION, lambda m: evaluation.append(json.loads(m.data)), LATCHED)
    panel.create_subscription(MarkerArray, P.CONTEXT_MARKERS, contexts.append, LATCHED)
    panel.create_subscription(MarkerArray, P.MAP_MARKERS, maps.append, LATCHED)
    panel.create_subscription(MarkerArray, P.MARKERS, virtual_markers.append, LATCHED)
    for topic in ['/v2x/srm','/v2x/bsm','/initialpose','/control/command/control_cmd',
                  '/planning/scenario_planning/max_velocity',
                  '/planning/scenario_planning/max_velocity_candidates',
                  '/planning/scenario_planning/clear_velocity_limit', P.LIVE['lateral_offset']]:
        fixture.create_subscription(String, topic, forbidden.append, OBSERVATION_QOS)
    from std_srvs.srv import Trigger
    for name in ['/api/routing/clear_route','/api/routing/set_route_points',
                 '/api/localization/initialize','/api/operation_mode/change_to_autonomous',
                 '/api/operation_mode/change_to_stop', '/v2x/emergency_yield/confirm_resume',
                 '/v2x/emergency_yield/prepare_reset', '/v2x/emergency_yield/clear_failure',
                 '/emergency_yield/release_yield','/control/vehicle_cmd_gate/set_stop']:
        def trip(req, response):
            forbidden.append(True)
            return response
        fixture.create_service(Trigger, name, trip)
    fixture_data = tmp_path/'map.cdr'
    fixture_data.write_bytes(data)
    writer_log = (tmp_path/'live_writer.log').open('w')
    writer = subprocess.Popen([sys.executable, str(Path(__file__).with_name('live_fixture.py')),
                               '--domain', str(live_id), '--map-bin', str(fixture_data)],
                              stdout=writer_log, stderr=writer_log, env=os.environ.copy())
    lease = panel.create_publisher(String, P.LEASE, 10)
    panel.create_timer(.1, lambda: lease.publish(String(data=str(0xf0000001))))
    action = ActionClient(panel, SimulateEmergencyApproach, P.ACTION)
    executors = []
    for ctx, node in [(live,fixture),(shadow,panel)]:
        ex = MultiThreadedExecutor(context=ctx, num_threads=3)
        ex.add_node(node)
        executors.append(ex)
        threading.Thread(target=ex.spin, daemon=True).start()
    processes, logs = [], []
    args = ['--live-domain',str(live_id),'--shadow-domain',str(shadow_id), '--params-file',str(params), '--mode',mode]
    try:
        for module, extra in [('evaluator',[]),('backend',['--fault-profile',fault])]:
            log = (tmp_path/(module+'.log')).open('w')
            logs.append(log)
            process = subprocess.Popen([sys.executable,'-c',f'from vehicle_test_tools.{module} import main; main()']+args+extra,
                                       stdout=log,stderr=log,env=os.environ.copy())
            processes.append(process)
        details = lambda: dict(status=[{k:s.get(k) for k in ('state','reason','isolation_error','evaluator_age_s')} for s in observed[-1:]], evaluation=[{k:e.get(k) for k in ('ready','error','session')} for e in evaluation[-1:]],
                              logs={p.name:p.read_text() for p in tmp_path.glob('*.log')})
        wait(lambda: observed and evaluation and evaluation[-1]['ready'] and observed[-1]['isolation_verified']
             and action.server_is_ready(), detail=details)
        assert evaluation[-1]['pid'] == processes[0].pid != processes[1].pid
        assert not evaluation[-1]['execute_actions']
        assert maps and contexts
        assert {'LIVE_LANELET_MAP','LIVE_ACTIVE_ROUTE'} <= {m.ns for m in maps[-1].markers}
        assert observed[-1]['mode'] == evaluation[-1]['mode'] == mode
        assert not observed[-1]['deployment_profile']['physical_actuation_enabled']
        other_profile = OperatingProfile('simulation-validation' if mode == 'shadow' else 'shadow')
        assert not panel.get_publishers_info_by_topic(other_profile.srm)
        assert not panel.get_publishers_info_by_topic(other_profile.bsm)
        if format == 'both' and fault == 'none':
            preflight = subprocess.run([sys.executable,'-c','from vehicle_test_tools.preflight import main; raise SystemExit(main())']
                                      + args + ['--expect-running','--timeout','1.5'], text=True,capture_output=True, timeout=10.)
            report = json.loads(preflight.stdout)
            assert preflight.returncode == 0, [c for c in report['checks'] if c['status']=='FAIL']
            assert report['read_only'] and report['ok']
            assert any(c['check']=='binary_map_decode' and c['status']=='PASS' for c in report['checks'])
        goal = SimulateEmergencyApproach.Goal()
        goal.scenario, goal.requestor_id = 'behind', 0xf0000001
        goal.initial_gap_m, goal.ambulance_speed_mps = 100., 15.
        goal.publish_rate_hz, goal.max_duration_s, goal.pass_distance_m = 10., 5.2 if fault == 'source-switching' else 2.8, 200.
        goal.bsm_accuracy_m, goal.response_type, goal.output_format = .3, 'emergency', format
        handle = result(action.send_goal_async(goal))
        assert handle.accepted, details()
        done = handle.get_result_async()
        wait(done.done, seconds=9., detail=details)
        assert done.result().result.success, details()
        algorithms = [e['algorithm'] for e in evaluation if e.get('algorithm')]
        assert algorithms, details()
        last = algorithms[-1]
        counts = last['input_counts']
        expected = {'srm','bsm'} if format == 'both' else {format}
        assert {s for s,n in counts.items() if n['received']} == expected
        if fault == 'none':
            from cuip_v2x_emergency_yield.srm_adapter import read_srm
            from cuip_v2x_emergency_yield.bsm_adapter import read_bsm
            measurement = {}
            for source in expected:
                topic = profile.srm if source == 'srm' else profile.bsm
                received = [(when, text) for t, when, text in observations if t == topic]
                assert len(received) >= 10, (source, len(received))
                hz = (len(received)-1)/(received[-1][0]-received[0][0])
                assert 7.5 <= hz <= 12.5, (source, hz)  # localhost DDS/scheduler tolerance
                decoded = [(read_srm(text, time.time(), monitored=[], prefer_j2735=True)
                            if source == 'srm' else read_bsm(text, time.time())) for _, text in received]
                assert all(o.station_id == 0xf0000001 and o.speed_mps == pytest.approx(15., abs=.02)
                           and o.heading_deg == pytest.approx(90., abs=.02) for o in decoded)
                positions = [TmercProjection('TransverseMercator', 'WGS84', 35., -85., 1.).forward(o.lat, o.lon)
                             for o in decoded]
                assert all(abs(y) <= .02 for x, y in positions)
                elapsed = decoded[-1].source_timestamp-decoded[0].source_timestamp
                assert elapsed > 1. and positions[-1][0] > positions[0][0]
                assert (positions[-1][0]-positions[0][0])/elapsed == pytest.approx(15., abs=.1)
                measurement[source] = dict(received=len(received), measured_hz=hz,
                    travel_m=positions[-1][0]-positions[0][0], source_elapsed_s=elapsed)
            (tmp_path/'observation_measurements.json').write_text(json.dumps(measurement, indent=2))
        if fault == 'stale':
            assert all(counts[s]['accepted'] == 0 and counts[s]['rejected'] > 0 for s in expected)
            assert sum(last['rejected_by_source'].values()) > 0
        else:
            assert any(t.get('cls')=='BEHIND_APPROACHING' for a in algorithms for t in a['tracks']), details()
            assert any(a['coordinator_state'] in ('MONITORING','STOPPING') for a in algorithms)
            assert all(counts[s]['accepted'] > 0 for s in expected)
        if fault in ('duplicates','malformed'):
            assert any(counts[s]['rejected'] > 0 for s in expected), counts
        if fault == 'source-switching':
            sources = [t['inputs']['active'] for a in algorithms for t in a['tracks']]
            assert 'srm' in sources and sources[-1] == 'bsm', sources
            assert any(t['inputs']['switches'] >= 2 for a in algorithms for t in a['tracks'])
        if fault in ('packet-loss','source-switching'):
            assert observed[-1]['transport_counts']['dropped'] > 0
        if fault == 'delayed':
            assert observed[-1]['transport_counts']['delayed'] > 0
        assert all(not a['execute_actions'] and not a['physical_stop_accepted'] for a in algorithms)
        assert not forbidden
        live_outputs = [topic for topic, _ in fixture.get_topic_names_and_types()
                        for info in fixture.get_publishers_info_by_topic(topic)
                        if info.node_name in ('vehicle_test_live_reader','vehicle_test_backend','vehicle_test_evaluator')]
        assert live_outputs == []
        if format == 'both' and fault == 'none':
            # Cancel the shared generator in each enabled profile. The synthetic
            # markers disappear while live map/ego context remains available.
            handle = result(action.send_goal_async(goal))
            assert handle.accepted
            wait(lambda: observed[-1]['state'] == 'RUNNING')
            assert result(handle.cancel_goal_async()).goals_canceling
            assert result(handle.get_result_async()).status == 5  # STATUS_CANCELED
            wait(lambda: virtual_markers and any(m.action == Marker.DELETEALL for m in virtual_markers[-1].markers))
            time.sleep(.2)
            count = len(observations)
            time.sleep(.3)
            assert len(observations) == count
            assert contexts[-1].markers and maps[-1].markers
            # Reuse the same frontend/generator, then lose the independent evaluator.
            wait(lambda: evaluation and evaluation[-1]['ready'])
            handle = result(action.send_goal_async(goal))
            assert handle.accepted
            wait(lambda: observed[-1]['state'] == 'RUNNING')
            stop(processes[0])
            end = result(handle.get_result_async())
            assert not end.result.success and 'evaluator' in end.result.message.lower()
            time.sleep(.2)
            count = len(observations)
            time.sleep(.3)
            assert len(observations) == count
    finally:
        for process in reversed(processes):
            stop(process)
        for log in logs:
            log.close()
        for ex in reversed(executors):
            ex.shutdown(timeout_sec=3.)
        stop(writer)
        writer_log.close()
        panel.destroy_node()
        fixture.destroy_node()
        shadow.shutdown()
        live.shutdown()
