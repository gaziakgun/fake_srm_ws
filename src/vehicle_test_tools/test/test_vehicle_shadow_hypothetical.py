"""Hypothetical evaluation in the real SHADOW coordinator, vehicle in MANUAL, end to end.

Isolated development domains only (never 5): fake VEHICLE 155 (custom CYCLONEDDS_URI,
ROS_LOCALHOST_ONLY=0, loopback), REPLICA 192 and SHADOW 191 (the XM1 layout; the hypothetical
test profile pins the replica to 192). The fixture plays a parked XM1 in
MANUAL (operation mode STOP, Autoware control disabled). Phases:

A. ordinary shadow configuration: the real coordinator stays IDLE ("autonomous control not
   active"), reports no hypothetical block and recommends nothing (unchanged behaviour);
B. a backend expecting the hypothetical evaluation refuses an ordinary coordinator;
C. hypothetical configuration, full behind encounter: the real coordinator still IDLE; the
   hypothetical block recommends request_stop before the passage, holds during it and
   releases after it; real coordinator and independent evaluator recorded separately;
D. invalid route (relayed from the vehicle domain): no eligible hypothetical recommendation;
E. isolation loss (a second context publisher in the replica): evaluation unavailable,
   delivery refused.
Throughout: no command, no synthetic or diagnostic message and no foreign endpoint in the
vehicle domain; its operation mode is published by the fixture only.
"""
import json
import os
import re
import subprocess
import threading
import time
from pathlib import Path

from rclpy.action import ActionClient
from rclpy.context import Context
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.serialization import deserialize_message
from std_msgs.msg import String
from std_srvs.srv import Trigger
from nav_msgs.msg import Odometry
from diagnostic_msgs.msg import DiagnosticArray
from autoware_map_msgs.msg import LaneletMapBin, MapProjectorInfo
from autoware_planning_msgs.msg import LaneletRoute, LaneletSegment, LaneletPrimitive, Trajectory, TrajectoryPoint
from autoware_adapi_v1_msgs.msg import OperationModeState, RouteState
from tier4_control_msgs.msg import IsStopped
from tier4_control_msgs.srv import SetStop
from fake_srm_interfaces.action import SimulateEmergencyApproach

from vehicle_test_tools.backend import LATCHED, BEST_EFFORT
from vehicle_test_tools import policy as P
from vehicle_test_tools import vehicle_shadow as V
from vehicle_test_tools.vehicle_shadow_record import REAL, EVALUATOR
from test_ros_e2e import binary_context, wait, result  # noqa: F401
from test_simulator_integration import stop_test_group
from test_vehicle_shadow_integration import CUSTOM_DDS, TRAPS

VEHICLE, REPLICA, SHADOW = 155, 192, 191
FIXTURE = 'xm1_manual_stand_in_fixture'
MANUAL = dict(mode=OperationModeState.STOP, is_autoware_control_enabled=False, is_autonomous_mode_available=True)


def test_hypothetical_evaluation_in_manual_mode_is_isolated_and_never_executed(binary_context, tmp_path):
    data, projector, _ = binary_context
    uri = tmp_path/'xm1_like_cyclonedds.xml'
    uri.write_text(CUSTOM_DDS)
    contexts = {}
    for name, domain in (('vehicle', VEHICLE), ('replica', REPLICA), ('shadow', SHADOW)):
        contexts[name] = Context()
        contexts[name].init(args=[], domain_id=domain)
    fixture = Node(FIXTURE, context=contexts['vehicle'], enable_rosout=False, start_parameter_services=False)
    vehicle_seen = {t: 0 for t in ('/v2x/srm', '/v2x/bsm', '/diagnostics', P.LIVE['algorithm'],
                                   P.LIVE['heartbeat'], V.RELAY_STATUS, *V.TARGETS.values())}

    def seen(topic):
        def count(_msg):
            vehicle_seen[topic] += 1
        return count
    for topic in vehicle_seen:
        fixture.create_subscription(DiagnosticArray if topic == '/diagnostics' else String, topic, seen(topic), 10)
    mode_seen = []
    fixture.create_subscription(OperationModeState, '/api/operation_mode/state', mode_seen.append, LATCHED)
    pubs = dict(projector=fixture.create_publisher(MapProjectorInfo, P.LIVE['projector'], LATCHED),
                map=fixture.create_publisher(LaneletMapBin, P.LIVE['map'], LATCHED),
                route=fixture.create_publisher(LaneletRoute, P.LIVE['route'], LATCHED),
                route_state=fixture.create_publisher(RouteState, '/api/routing/state', LATCHED),
                mode=fixture.create_publisher(OperationModeState, '/api/operation_mode/state', LATCHED),
                gate=fixture.create_publisher(IsStopped, '/control/vehicle_cmd_gate/is_stopped', LATCHED),
                odom=fixture.create_publisher(Odometry, P.LIVE['odom'], BEST_EFFORT),
                trajectory=fixture.create_publisher(Trajectory, '/planning/scenario_planning/trajectory', BEST_EFFORT))
    stop_calls, trapped = [], []

    def set_stop(req, res):
        stop_calls.append((req.stop, req.request_source))
        res.status.success = True
        return res
    fixture.create_service(SetStop, '/control/vehicle_cmd_gate/set_stop', set_stop)
    for name in TRAPS:
        def trap(_req, res, n=name):
            trapped.append(n)
            return res
        fixture.create_service(Trigger, name, trap)
    route = LaneletRoute()
    route.header.frame_id = 'map'
    route.uuid.uuid[0] = 1
    segment = LaneletSegment()
    segment.preferred_primitive = LaneletPrimitive(id=1, primitive_type='lane')
    segment.primitives = [segment.preferred_primitive]
    route.segments = [segment]
    route.goal_pose.position.x, route.goal_pose.orientation.w = 900., 1.
    pubs['projector'].publish(projector)
    pubs['map'].publish(deserialize_message(data, LaneletMapBin))
    pubs['route'].publish(route)
    pubs['route_state'].publish(RouteState(state=RouteState.SET))
    pubs['mode'].publish(OperationModeState(**MANUAL))
    pubs['gate'].publish(IsStopped(data=False, requested_sources=[]))

    def drive():   # parked
        stamp = fixture.get_clock().now().to_msg()
        odom = Odometry()
        odom.header.frame_id, odom.header.stamp, odom.child_frame_id = 'map', stamp, 'base_link'
        odom.pose.pose.position.x, odom.pose.pose.orientation.w = 200., 1.
        pubs['odom'].publish(odom)
        path = Trajectory()
        path.header.frame_id, path.header.stamp = 'map', stamp
        for delta in (0., 10., 30., 60.):
            point = TrajectoryPoint()
            point.pose.position.x, point.pose.orientation.w = 200.+delta, 1.
            path.points.append(point)
        pubs['trajectory'].publish(path)
    fixture.create_timer(.04, drive)

    executors = []

    def spin(ctx, node):
        ex = MultiThreadedExecutor(context=ctx, num_threads=3)
        ex.add_node(node)
        executors.append(ex)
        threading.Thread(target=ex.spin, daemon=True).start()
    spin(contexts['vehicle'], fixture)

    states, backend_status = [], []
    observer = panel = action = None
    processes, logs = {}, []
    base = {k: v for k, v in os.environ.items() if k not in ('CYCLONEDDS_URI', 'ROS_DOMAIN_ID')}

    def start(name, args, **env):
        log = (tmp_path/(name+'.log')).open('w')
        logs.append(log)
        processes[name] = subprocess.Popen(args, stdout=log, stderr=subprocess.STDOUT, start_new_session=True,
                                           env=dict(base, **env))
        return processes[name]

    def last():
        return states[-1] if states else {}

    def details():
        return dict(backend=[{k: s.get(k) for k in ('state', 'reason', 'isolation_error')} for s in backend_status[-1:]],
                    coordinator={k: last().get(k) for k in ('state', 'reason', 'recommended_action', 'error')},
                    hypothetical=last().get('hypothetical_evaluation'),
                    logs={p.name: p.read_text()[-3000:] for p in tmp_path.glob('*.log')})

    def isolation_error():
        return backend_status[-1].get('isolation_error', '') if backend_status else ''

    def coordinator(hypothetical):
        return start('coordinator_' + hypothetical, [
            'ros2', 'launch', 'vehicle_test_tools', 'vehicle_shadow_coordinator.launch.py',
            f'vehicle_domain:={VEHICLE}', f'replica_domain:={REPLICA}', f'shadow_domain:={SHADOW}',
            'vehicle_model:=pacifica_vehicle', f'hypothetical_evaluation:={hypothetical}'],
            ROS_DOMAIN_ID=str(REPLICA), ROS_LOCALHOST_ONLY='1')

    def backend(hypothetical):
        return start('backend_' + hypothetical, [
            'ros2', 'launch', 'vehicle_test_tools', 'vehicle_test_vehicle_shadow.launch.py',
            f'vehicle_domain:={VEHICLE}', f'replica_domain:={REPLICA}', f'shadow_domain:={SHADOW}',
            f'log_root:={tmp_path/"sessions"}', f'hypothetical_evaluation:={hypothetical}'],
            ROS_DOMAIN_ID=str(SHADOW), ROS_LOCALHOST_ONLY='0', CYCLONEDDS_URI='file://'+str(uri))

    def gone(*names):
        wait(lambda: not set(names) & {n for n, _ in observer.get_node_names_and_namespaces()},
             seconds=30., detail=details)

    def goal(gap=100., pass_m=200., duration=30.):
        g = SimulateEmergencyApproach.Goal()
        g.scenario, g.requestor_id, g.output_format = 'behind', V.DEFAULT_STATION, 'both'
        g.initial_gap_m, g.ambulance_speed_mps = gap, 15.
        g.publish_rate_hz, g.max_duration_s, g.pass_distance_m = 10., duration, pass_m
        g.bsm_accuracy_m, g.response_type = .3, 'emergency'
        return g

    def yield_usage(log):
        """(cpu seconds, rss MiB) of the shadow emergency_yield process started by ``log``."""
        pid = int(re.search(r'\[emergency_yield-\d+\]: process started with pid \[(\d+)\]',
                            (tmp_path/log).read_text()).group(1))
        fields = Path(f'/proc/{pid}/stat').read_text().rsplit(')', 1)[1].split()
        rss = next(int(line.split()[1]) for line in Path(f'/proc/{pid}/status').read_text().splitlines()
                   if line.startswith('VmRSS:'))
        return (int(fields[11])+int(fields[12]))/os.sysconf('SC_CLK_TCK'), rss/1024, time.monotonic()

    def cpu(before, after):
        return dict(cpu_percent=round(100*(after[0]-before[0])/(after[2]-before[2]), 1), rss_mib=round(after[1], 1))

    def ready():
        wait(lambda: backend_status and backend_status[-1].get('isolation_verified') and not isolation_error()
             and backend_status[-1]['evaluator'].get('ready') and action.server_is_ready(),
             seconds=40., detail=details)

    relay_children = []
    report = {}
    try:
        start('relay', ['ros2', 'run', 'vehicle_test_tools', 'vehicle_test_context_relay',
                        '--vehicle-domain', str(VEHICLE), '--replica-domain', str(REPLICA),
                        '--shadow-domain', str(SHADOW)],
              ROS_DOMAIN_ID=str(VEHICLE), ROS_LOCALHOST_ONLY='0', CYCLONEDDS_URI='file://'+str(uri))
        wait(lambda: re.search(r'tap pid (\d+).*mirror pid (\d+)', (tmp_path/'relay.log').read_text()),
             seconds=30., detail=details)
        relay_children = [int(x) for x in re.search(r'tap pid (\d+).*mirror pid (\d+)',
                                                     (tmp_path/'relay.log').read_text()).groups()]
        observer = Node(f'_ros2cli_{os.getpid()}', context=contexts['replica'], enable_rosout=False,
                        start_parameter_services=False)
        panel = Node('vehicle_test_panel', context=contexts['shadow'], enable_rosout=False,
                     start_parameter_services=False)
        observer.create_subscription(String, P.LIVE['algorithm'], lambda m: states.append(json.loads(m.data)), LATCHED)
        panel.create_subscription(String, P.STATUS, lambda m: backend_status.append(json.loads(m.data)), LATCHED)
        lease = panel.create_publisher(String, P.LEASE, 10)
        panel.create_timer(.1, lambda: lease.publish(String(data=str(V.DEFAULT_STATION))))
        action = ActionClient(panel, SimulateEmergencyApproach, P.ACTION)
        spin(contexts['replica'], observer)
        spin(contexts['shadow'], panel)

        # ---- A. ordinary shadow configuration in MANUAL: unchanged.
        coordinator('false')
        wait(lambda: last().get('ev_classifier', {}).get('available'), seconds=30., detail=details)
        backend('false')
        ready()
        mark = len(states)
        usage_a = yield_usage('coordinator_false.log')
        handle = result(action.send_goal_async(goal(duration=12.)))
        assert handle.accepted, details()
        wait(lambda: any(t.get('cls') == 'BEHIND_APPROACHING'
                         for s in states[-5:] for t in s.get('ev_classifier', {}).get('tracks', [])),
             seconds=15., detail=details)
        time.sleep(3.)
        report['resources'] = dict(ordinary=cpu(usage_a, yield_usage('coordinator_false.log')))
        ordinary = states[mark:]
        assert {s['state'] for s in ordinary} == {'IDLE'}
        assert {s['recommended_action'] for s in ordinary} == {'none'}
        assert {s['executed_action'] for s in ordinary} == {'none'}
        assert all('hypothetical_evaluation' not in s for s in ordinary)
        assert ordinary[-1]['reason'] == 'autonomous control not active' and ordinary[-1]['autonomous'] is False
        assert all(V.coordinator_status_error(s, 0., False) == '' for s in ordinary)
        result(handle.cancel_goal_async())
        result(handle.get_result_async())
        report['ordinary'] = dict(states=sorted({s['state'] for s in ordinary}), reason=ordinary[-1]['reason'],
                                  recommended=sorted({s['recommended_action'] for s in ordinary}),
                                  hypothetical_block_present=False)

        # ---- B. a backend expecting the hypothetical evaluation refuses the ordinary coordinator.
        stop_test_group(processes['backend_false'])
        gone('vehicle_test_backend', 'vehicle_test_evaluator', V.SINK_NODE)
        backend_status.clear()
        backend('true')
        wait(lambda: 'Hypothetical evaluation was requested' in isolation_error(), seconds=40., detail=details)
        mismatch = isolation_error()
        assert not result(action.send_goal_async(goal())).accepted

        # ---- C. hypothetical configuration: full encounter, real coordinator stays IDLE.
        stop_test_group(processes['coordinator_false'])
        gone('emergency_yield', 'emergency_yield_supervisor')
        coordinator('true')
        wait(lambda: (last().get('hypothetical_evaluation') or {}).get('available')
             and last().get('ev_classifier', {}).get('available'), seconds=40., detail=details)
        ready()
        mark = len(states)
        usage_c = yield_usage('coordinator_true.log')
        handle = result(action.send_goal_async(goal()))
        assert handle.accepted, details()
        future = handle.get_result_async()
        wait(future.done, seconds=60., detail=details)
        outcome = future.result()
        report['resources']['hypothetical'] = cpu(usage_c, yield_usage('coordinator_true.log'))
        assert outcome.result.success, (outcome.result.message, details())
        directory = Path(backend_status[-1]['vehicle_shadow_delivery']['record']['directory'])
        wait(lambda: (directory/'comparison.json').exists(), seconds=20., detail=details)
        encounter = states[mark:]
        hyp = [s['hypothetical_evaluation'] for s in encounter]
        # Real coordinator: unchanged, IDLE, nothing recommended or executed.
        assert {s['state'] for s in encounter} == {'IDLE'} and {s['recommended_action'] for s in encounter} == {'none'}
        assert {s['executed_action'] for s in encounter} == {'none'}
        assert {s['reason'] for s in encounter if s['reason'].startswith('autonomous')} == {'autonomous control not active'}
        assert all(V.coordinator_status_error(s, 0., True) == '' for s in encounter)
        # Hypothetical: separate, labelled, observed mode unchanged, never executed.
        assert all(h['available'] and h['executed_action'] == 'none' for h in hyp)
        assert {h['actual_operation_mode'] for h in hyp} == {'STOP'} and not any(h['actual_autonomous_ready'] for h in hyp)
        actions = [h['recommended_action'] for h in hyp]
        sequence = [t['state'] for t in hyp[-1]['transitions']]
        assert 'request_stop' in actions and 'release_stop' in actions, sequence
        assert actions.index('request_stop') < actions.index('release_stop')
        assert {'STOPPING', 'WAITING_FOR_AMBULANCE', 'RESUMING'} <= set(sequence), sequence
        assert hyp[-1]['state'] == 'IDLE' and hyp[-1]['completed_yields'] >= 1
        classes = [t['cls'] for s in encounter for t in s.get('ev_classifier', {}).get('tracks', [])]
        assert 'BEHIND_APPROACHING' in classes and 'AHEAD_MOVING' in classes
        stop_at = next(i for i, a in enumerate(actions) if a == 'request_stop')
        stop_status = encounter[stop_at]
        behind = [t for t in stop_status['ev_classifier']['tracks'] if t['station'] == V.DEFAULT_STATION]
        assert behind and behind[0]['cls'] == 'BEHIND_APPROACHING', behind
        # Records: separate files, timestamped, and a comparison.
        real = [json.loads(line) for line in (directory/REAL).read_text().splitlines()]
        evaluator = [json.loads(line) for line in (directory/EVALUATOR).read_text().splitlines()]
        assert real and evaluator and {r['source'] for r in real} == {'real_coordinator'}
        assert {r['source'] for r in evaluator} == {'independent_evaluator'}
        assert any(r['after_scenario_end'] for r in real)
        assert all(r['status'].get('hypothetical_evaluation') for r in real)
        session = backend_status[-1]['session']
        assert {(r['scenario_id'], r['session'], r['scenario'], r['station_id']) for r in real + evaluator} == {
            (directory.name, session, 'behind', V.DEFAULT_STATION)}
        complete = real[len(real)//2]['status']
        assert {'state', 'reason', 'recommended_action', 'executed_action', 'action_authority', 'ev_classifier',
                'srm_hold', 'timing', 'hypothetical_evaluation'} <= set(complete)
        assert set(complete['hypothetical_evaluation']['assumed']) == {
            'autonomous_control', 'stop_acceptance', 'standstill', 'resume_readiness'}
        released = [r['status']['hypothetical_evaluation'] for r in real
                    if r['status']['hypothetical_evaluation']['recommended_action'] == 'release_stop']
        assert released and all(h['release_verified'] is False for h in released)
        samples = [json.loads(line) for line in (directory/'samples.jsonl').read_text().splitlines()
                   if '"relative_longitudinal_m"' in line]
        passage_s = next(s['elapsed_s'] for s in samples if s['relative_longitudinal_m'] >= 0)
        comparison = json.loads((directory/'comparison.json').read_text())
        onset = comparison['real_coordinator_hypothetical']['first_request_stop_s']
        release = comparison['real_coordinator_hypothetical']['first_release_stop_s']
        assert comparison['agreement']['both_recommend_stop'], comparison
        assert onset < passage_s < release, (onset, passage_s, release)
        assert comparison['real_coordinator']['first_request_stop_s'] is None
        report['hypothetical'] = dict(
            transitions=hyp[-1]['transitions'], passage_elapsed_s=passage_s, comparison=comparison,
            classes=list(dict.fromkeys(classes)), mismatch_refusal=mismatch,
            record_files=sorted(p.name for p in directory.iterdir()),
            real_coordinator_lines=len(real), evaluator_lines=len(evaluator))
        wait(lambda: not isolation_error(), seconds=20., detail=details)

        # ---- D. invalid route, relayed from the vehicle domain: no eligible recommendation.
        pubs['route_state'].publish(RouteState(state=RouteState.UNSET))
        wait(lambda: 'mission route not ready' in (last().get('hypothetical_evaluation') or {}).get('eligibility_reason', ''),
             seconds=15., detail=details)
        mark = len(states)
        handle = result(action.send_goal_async(goal(duration=10.)))
        assert handle.accepted, details()
        time.sleep(6.)
        invalid = [s['hypothetical_evaluation'] for s in states[mark:]]
        assert {h['recommended_action'] for h in invalid} == {'none'}
        assert not any(h['hypothetical_decision_eligible'] for h in invalid)
        assert all('mission route not ready' in h['eligibility_reason'] for h in invalid)
        assert any(h['eligibility_reason'] == 'mission route not ready' for h in invalid)   # SRM valid meanwhile
        result(handle.cancel_goal_async())
        result(handle.get_result_async())
        pubs['route_state'].publish(RouteState(state=RouteState.SET))
        wait(lambda: (last().get('hypothetical_evaluation') or {}).get('eligibility_reason', '').startswith(
            ('SRM timeout', 'eligible')), seconds=15., detail=details)
        report['invalid_route'] = dict(recommended=sorted({h['recommended_action'] for h in invalid}),
                                       reason=invalid[-1]['eligibility_reason'])

        # ---- E. isolation loss: a second operation-mode publisher in the replica domain.
        wait(lambda: not isolation_error(), seconds=20., detail=details)
        intruder = observer.create_publisher(OperationModeState, '/api/operation_mode/state', LATCHED)
        intruder.publish(OperationModeState(mode=OperationModeState.AUTONOMOUS, is_autoware_control_enabled=True))
        try:
            wait(lambda: not (last().get('hypothetical_evaluation') or {}).get('available', True), seconds=15.,
                 detail=details)
            lost = last()['hypothetical_evaluation']
            assert lost['recommended_action'] == 'none' and 'must come only from' in lost['unavailable_reason']
            assert last()['autonomous'] is False      # the real node rejected the second mode source too
            wait(lambda: isolation_error(), seconds=10., detail=details)
            assert not result(action.send_goal_async(goal())).accepted
            report['isolation_loss'] = dict(hypothetical=lost['unavailable_reason'], delivery=isolation_error())
        finally:
            observer.destroy_publisher(intruder)
        wait(lambda: (last().get('hypothetical_evaluation') or {}).get('available'), seconds=20., detail=details)

        # ---- the vehicle domain stayed untouched.
        assert stop_calls == [] and trapped == [], (stop_calls, trapped)
        assert all(count == 0 for count in vehicle_seen.values()), vehicle_seen
        assert [e.node_name for e in fixture.get_publishers_info_by_topic('/api/operation_mode/state')] == [FIXTURE]
        assert all(not m.is_autoware_control_enabled for m in mode_seen)
        names = {n for n, _ in fixture.get_node_names_and_namespaces()}
        taps = {n for n in names if n.startswith(V.TAP_PREFIX)}
        assert len(taps) == 1 and names - taps <= {FIXTURE}, names
        for topic, _ in fixture.get_topic_names_and_types():
            for endpoint in fixture.get_publishers_info_by_topic(topic):
                assert endpoint.node_name == FIXTURE, (topic, endpoint.node_name)
        report.update(domains=dict(vehicle=VEHICLE, replica=REPLICA, shadow=SHADOW),
                      synthetic_or_diagnostic_into_vehicle_domain=vehicle_seen, set_stop_calls=stop_calls,
                      trapped=trapped, vehicle_operation_mode_publishers=[FIXTURE])
        out = os.environ.get('VEHICLE_SHADOW_HYPOTHETICAL_REPORT')
        if out:
            Path(out).write_text(json.dumps(report, indent=2, default=str))
    finally:
        for name in list(processes):
            stop_test_group(processes[name])
        for pid in relay_children:
            try:
                os.killpg(pid, 9)
            except ProcessLookupError:
                pass
        for log in logs:
            log.close()
        for ex in reversed(executors):
            ex.shutdown(timeout_sec=3.)
        for node in (panel, observer, fixture):
            if node is not None:
                node.destroy_node()
        for ctx in contexts.values():
            ctx.try_shutdown()
