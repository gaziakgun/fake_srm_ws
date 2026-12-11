"""Physical-vehicle SHADOW integration, end to end, on isolated development domains only.

  fake VEHICLE domain 152  (custom CYCLONEDDS_URI, ROS_LOCALHOST_ONLY=0, bound to loopback)
      the fixture plays Autoware: latched context incl. is_stopped with a zero stamp,
      stationary odometry, trajectory, a counting set_stop server and trap services, and
      watchers for /v2x/srm, /v2x/bsm, /diagnostics and every synthetic topic.
  -> vehicle_test_context_relay (tap subscribe-only, OS pipe, mirror)
  REPLICA domain 153 (localhost): installed, unchanged emergency_yield + supervisor via
      vehicle_shadow_coordinator.launch.py with the pinned test input; backend live reader
      and the vehicle shadow sink.
  SHADOW domain 154 (localhost): existing evaluator, backend, and a panel stand-in.

Never uses domain 5 or the operational network.
"""
import json
import os
import re
import subprocess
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
import threading

from vehicle_test_tools.backend import LATCHED, BEST_EFFORT
from vehicle_test_tools import policy as P
from vehicle_test_tools import vehicle_shadow as V
from test_ros_e2e import binary_context, wait, result  # noqa: F401
from test_simulator_integration import stop_test_group

VEHICLE, REPLICA, SHADOW = 152, 153, 154
FIXTURE = 'xm1_stand_in_autoware_fixture'
TRAPS = ['/api/routing/clear_route', '/api/routing/set_route_points', '/api/routing/change_route_points',
         '/api/localization/initialize', '/api/operation_mode/change_to_autonomous',
         '/api/operation_mode/change_to_stop', '/v2x/emergency_yield/confirm_resume']
CUSTOM_DDS = """<?xml version="1.0" encoding="UTF-8"?>
<CycloneDDS xmlns="https://cdds.io/config"><Domain Id="any">
  <General><Interfaces><NetworkInterface address="127.0.0.1"/></Interfaces>
    <AllowMulticast>false</AllowMulticast></General>
  <Discovery><Peers><Peer address="127.0.0.1"/></Peers><ParticipantIndex>auto</ParticipantIndex>
    <MaxAutoParticipantIndex>40</MaxAutoParticipantIndex></Discovery>
</Domain></CycloneDDS>
"""


def test_vehicle_shadow_pipeline_is_passive_and_fails_closed(binary_context, tmp_path):
    data, projector, _ = binary_context
    uri = tmp_path/'xm1_like_cyclonedds.xml'
    uri.write_text(CUSTOM_DDS)
    contexts = {}
    for name, domain in (('vehicle', VEHICLE), ('replica', REPLICA), ('shadow', SHADOW)):
        contexts[name] = Context()
        contexts[name].init(args=[], domain_id=domain)
    fixture = Node(FIXTURE, context=contexts['vehicle'], enable_rosout=False, start_parameter_services=False)
    observer = panel = None

    # ---- fake vehicle: context publishers, stop gate, traps and leak watchers.
    vehicle_seen = {t: 0 for t in ('/v2x/srm', '/v2x/bsm', '/diagnostics', P.LIVE['algorithm'],
                                   P.LIVE['heartbeat'], V.RELAY_STATUS, *V.TARGETS.values())}

    def seen(topic):
        def count(_msg):
            vehicle_seen[topic] += 1
        return count
    for topic in vehicle_seen:
        kind = DiagnosticArray if topic == '/diagnostics' else String
        fixture.create_subscription(kind, topic, seen(topic), 10)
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
    pubs['mode'].publish(OperationModeState(mode=OperationModeState.AUTONOMOUS, is_autoware_control_enabled=True,
                                            is_autonomous_mode_available=True))
    pubs['gate'].publish(IsStopped(data=False, requested_sources=[]))   # stamp 0: as XM1's gate at startup

    def drive():   # stationary vehicle (the XM1 test is parked)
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

    states, replica_diag, backend_status, backflow = [], [], [], []
    # Markers injected later into the replica domain; they must never appear in the vehicle domain.
    fixture.create_subscription(IsStopped, '/control/vehicle_cmd_gate/is_stopped',
                                lambda m: 'REPLICA_BACKFLOW' in m.requested_sources and backflow.append(m), LATCHED)
    fixture.create_subscription(Odometry, P.LIVE['odom'],
                                lambda m: m.pose.pose.position.x == -12345. and backflow.append(m), BEST_EFFORT)
    executors = []

    def spin(ctx, node):
        ex = MultiThreadedExecutor(context=ctx, num_threads=3)
        ex.add_node(node)
        executors.append(ex)
        threading.Thread(target=ex.spin, daemon=True).start()
    spin(contexts['vehicle'], fixture)

    def attach_test_nodes():
        """Replica observer (named like a ros2 CLI process) and panel stand-in. Created only after
        the relay's startup probe, which refuses occupied test domains."""
        nonlocal observer, panel, action
        observer = Node(f'_ros2cli_{os.getpid()}', context=contexts['replica'], enable_rosout=False,
                        start_parameter_services=False)
        panel = Node('vehicle_test_panel', context=contexts['shadow'], enable_rosout=False,
                     start_parameter_services=False)
        observer.create_subscription(String, P.LIVE['algorithm'], lambda m: states.append(json.loads(m.data)), LATCHED)
        observer.create_subscription(DiagnosticArray, '/diagnostics', replica_diag.append, 10)
        panel.create_subscription(String, P.STATUS, lambda m: backend_status.append(json.loads(m.data)), LATCHED)
        lease = panel.create_publisher(String, P.LEASE, 10)
        panel.create_timer(.1, lambda: lease.publish(String(data=str(V.DEFAULT_STATION))))
        action = ActionClient(panel, SimulateEmergencyApproach, P.ACTION)
        spin(contexts['replica'], observer)
        spin(contexts['shadow'], panel)
    action = None

    processes, logs = {}, []
    base = {k: v for k, v in os.environ.items() if k not in ('CYCLONEDDS_URI', 'ROS_DOMAIN_ID')}

    def start(name, args, **env):
        log = (tmp_path/(name+'.log')).open('w')
        logs.append(log)
        processes[name] = subprocess.Popen(args, stdout=log, stderr=subprocess.STDOUT, start_new_session=True,
                                           env=dict(base, **env))
        return processes[name]

    def last_state():
        return states[-1] if states else {}

    def details():
        return dict(backend=[{k: s.get(k) for k in ('state', 'reason', 'isolation_error', 'isolation_verified',
                                                   'vehicle_shadow_delivery')} for s in backend_status[-1:]],
                    coordinator={k: last_state().get(k) for k in ('execution_mode', 'recommended_action',
                                                                    'executed_action', 'error')},
                    logs={p.name: p.read_text()[-4000:] for p in tmp_path.glob('*.log')})

    def isolation_error():
        return backend_status[-1].get('isolation_error', '') if backend_status else ''

    def started_pid(log, name):
        return int(re.search(r'\[' + name + r'-\d+\]: process started with pid \[(\d+)\]',
                             (tmp_path/log).read_text()).group(1))

    def environ(pid):
        raw = Path(f'/proc/{pid}/environ').read_bytes().split(b'\0')
        return dict(item.decode().split('=', 1) for item in raw if b'=' in item)

    def usage(pid):
        fields = Path(f'/proc/{pid}/stat').read_text().rsplit(')', 1)[1].split()
        rss = next(int(line.split()[1]) for line in Path(f'/proc/{pid}/status').read_text().splitlines()
                   if line.startswith('VmRSS:'))
        return (int(fields[11]) + int(fields[12])) / os.sysconf('SC_CLK_TCK'), rss

    relay_children = []
    try:
        # ---- startup check: an occupied test domain refuses the relay; nothing is started.
        occupant_ctx = Context()
        occupant_ctx.init(args=[], domain_id=SHADOW)
        occupant = Node('leftover_vehicle_test_panel', context=occupant_ctx, enable_rosout=False,
                        start_parameter_services=False)
        refused = start('relay_refused', ['ros2', 'run', 'vehicle_test_tools', 'vehicle_test_context_relay',
                                          '--vehicle-domain', str(VEHICLE), '--replica-domain', str(REPLICA),
                                          '--shadow-domain', str(SHADOW)],
                        ROS_DOMAIN_ID=str(VEHICLE), ROS_LOCALHOST_ONLY='0', CYCLONEDDS_URI='file://'+str(uri))
        assert refused.wait(timeout=60.) != 0
        occupied_message = (tmp_path/'relay_refused.log').read_text()
        assert f'shadow test domain {SHADOW} is occupied by: leftover_vehicle_test_panel' in occupied_message
        assert 'tap pid' not in occupied_message
        occupant.destroy_node()
        occupant_ctx.shutdown()

        relay = start('relay', ['ros2', 'run', 'vehicle_test_tools', 'vehicle_test_context_relay',
                                '--vehicle-domain', str(VEHICLE), '--replica-domain', str(REPLICA),
                                '--shadow-domain', str(SHADOW)],
                      ROS_DOMAIN_ID=str(VEHICLE), ROS_LOCALHOST_ONLY='0', CYCLONEDDS_URI='file://'+str(uri))
        wait(lambda: re.search(r'tap pid (\d+).*mirror pid (\d+)', (tmp_path/'relay.log').read_text()),
             detail=details)
        relay_children = [int(x) for x in re.search(r'tap pid (\d+).*mirror pid (\d+)',
                                                     (tmp_path/'relay.log').read_text()).groups()]
        tap_pid, mirror_pid = relay_children
        # One-way pipe and environment proof from the kernel's view of both children.
        tap_env, mirror_env = environ(tap_pid), environ(mirror_pid)
        assert tap_env['ROS_DOMAIN_ID'] == str(VEHICLE) and tap_env['CYCLONEDDS_URI'] == 'file://'+str(uri)
        assert tap_env['ROS_LOCALHOST_ONLY'] == '0'
        assert mirror_env['ROS_DOMAIN_ID'] == str(REPLICA) and mirror_env['ROS_LOCALHOST_ONLY'] == '1'
        assert 'CYCLONEDDS_URI' not in mirror_env
        fds = {f'tap{n}': os.readlink(f'/proc/{tap_pid}/fd/{n}') for n in (0, 1)}
        fds.update({f'mirror{n}': os.readlink(f'/proc/{mirror_pid}/fd/{n}') for n in (0, 1)})
        assert fds['tap0'] == '/dev/null' and fds['mirror1'] == '/dev/null', fds
        assert fds['tap1'].startswith('pipe:') and fds['tap1'] == fds['mirror0'], fds
        attach_test_nodes()
        # The coordinator launch refuses the vehicle's custom DDS file: nothing starts.
        bad = start('coordinator_with_uri', ['ros2', 'launch', 'vehicle_test_tools',
                                             'vehicle_shadow_coordinator.launch.py', f'vehicle_domain:={VEHICLE}',
                                             f'replica_domain:={REPLICA}', f'shadow_domain:={SHADOW}',
                                             'vehicle_model:=pacifica_vehicle'],
                    ROS_DOMAIN_ID=str(REPLICA), ROS_LOCALHOST_ONLY='1', CYCLONEDDS_URI='file://'+str(uri))
        assert bad.wait(timeout=60.) != 0
        assert 'no CYCLONEDDS_URI' in (tmp_path/'coordinator_with_uri.log').read_text()
        assert 'process started' not in (tmp_path/'coordinator_with_uri.log').read_text()
        start('coordinator', ['ros2', 'launch', 'vehicle_test_tools', 'vehicle_shadow_coordinator.launch.py',
                              f'vehicle_domain:={VEHICLE}', f'replica_domain:={REPLICA}',
                              f'shadow_domain:={SHADOW}', 'vehicle_model:=pacifica_vehicle'],
              ROS_DOMAIN_ID=str(REPLICA), ROS_LOCALHOST_ONLY='1')
        wait(lambda: last_state().get('ev_classifier', {}).get('available'), seconds=30., detail=details)
        start('panel_backend', ['ros2', 'launch', 'vehicle_test_tools', 'vehicle_test_vehicle_shadow.launch.py',
                                f'vehicle_domain:={VEHICLE}', f'replica_domain:={REPLICA}',
                                f'shadow_domain:={SHADOW}', f'log_root:={tmp_path/"sessions"}'],
              # as if started from the vehicle shell: the launch/process must drop the custom file
              ROS_DOMAIN_ID=str(SHADOW), ROS_LOCALHOST_ONLY='0', CYCLONEDDS_URI='file://'+str(uri))
        wait(lambda: backend_status and backend_status[-1].get('isolation_verified')
             and backend_status[-1]['evaluator'].get('ready') and action.server_is_ready(),
             seconds=30., detail=details)

        pids = dict(tap=tap_pid, mirror=mirror_pid,
                    emergency_yield=started_pid('coordinator.log', 'emergency_yield'),
                    yield_supervisor=started_pid('coordinator.log', 'yield_supervisor'),
                    backend=started_pid('panel_backend.log', 'vehicle_test_backend'),
                    evaluator=started_pid('panel_backend.log', 'vehicle_test_evaluator'))
        for name in ('emergency_yield', 'yield_supervisor'):
            env = environ(pids[name])
            assert 'CYCLONEDDS_URI' not in env and env['ROS_LOCALHOST_ONLY'] == '1', name
            assert env['ROS_DOMAIN_ID'] == str(REPLICA), name
        for name in ('backend', 'evaluator'):   # launch clears the file; main() also removes the key
            env = environ(pids[name])
            assert env.get('CYCLONEDDS_URI', '') == '' and env['ROS_LOCALHOST_ONLY'] == '1', name
        # Coordinator is the passive SHADOW coordinator with the pinned test input.
        status = last_state()
        assert V.coordinator_status_error(status, 0.) == '', status
        vsd = backend_status[-1]['vehicle_shadow_delivery']
        assert vsd['relay_ok'] and vsd['vehicle_domain'] == VEHICLE and vsd['replica_domain'] == REPLICA
        assert vsd['relay_topics']['/control/vehicle_cmd_gate/is_stopped']['forwarded'] >= 1

        # ---- behind approach, reserved station, synthetic data only in replica/shadow.
        goal = SimulateEmergencyApproach.Goal()
        goal.scenario, goal.requestor_id, goal.output_format = 'behind', V.DEFAULT_STATION, 'both'
        goal.initial_gap_m, goal.ambulance_speed_mps = 100., 15.
        goal.publish_rate_hz, goal.max_duration_s, goal.pass_distance_m = 10., 30., 200.
        goal.bsm_accuracy_m, goal.response_type = .3, 'emergency'
        handle = result(action.send_goal_async(goal))
        assert handle.accepted, details()
        before = ({k: usage(p) for k, p in pids.items()}, time.monotonic(),
                  sum(t['bytes'] for t in backend_status[-1]['vehicle_shadow_delivery']['relay_topics'].values()))
        wait(lambda: any(t.get('cls') == 'BEHIND_APPROACHING'
                         for s in states[-5:] for t in s.get('ev_classifier', {}).get('tracks', [])),
             seconds=15., detail=details)
        wait(lambda: backend_status[-1]['vehicle_shadow_delivery']['sent']['srm'] >= 10
             and backend_status[-1]['vehicle_shadow_delivery']['sent']['bsm'] >= 10, detail=details)
        time.sleep(2.)
        after = ({k: usage(p) for k, p in pids.items()}, time.monotonic(),
                 sum(t['bytes'] for t in backend_status[-1]['vehicle_shadow_delivery']['relay_topics'].values()))
        span = after[1] - before[1]
        resources = dict(interval_s=round(span, 2),
                         relay_bytes_per_s=round((after[2]-before[2])/span),
                         processes={k: dict(cpu_percent=round(100*(after[0][k][0]-before[0][k][0])/span, 1),
                                            rss_mib=round(after[0][k][1]/1024, 1)) for k in pids})
        recommended = sorted({s.get('recommended_action') for s in states})
        executed = sorted({s.get('executed_action') for s in states})
        encounter = last_state().get('srm_hold', {}).get('last_known_encounter')
        stats = last_state()['ev_classifier']['input_stats']
        assert stats['srm']['accepted'] >= 5 and stats['bsm']['accepted'] >= 5, stats
        assert set(executed) <= {'none', None}, executed
        assert encounter in (None, ['station', V.DEFAULT_STATION]), encounter
        assert all(V.coordinator_status_error(s, 0.) == '' for s in states)

        # ---- cancellation: forwarding stops within a bounded drain, inputs go stale.
        assert result(handle.cancel_goal_async()).goals_canceling
        assert result(handle.get_result_async()).status == 5
        time.sleep(.3)
        sent = dict(backend_status[-1]['vehicle_shadow_delivery']['sent'])
        time.sleep(1.)
        assert sent == backend_status[-1]['vehicle_shadow_delivery']['sent']
        wait(lambda: all(not t['inputs']['sources'][s]['fresh']
                         for t in last_state()['ev_classifier']['tracks'] for s in ('srm', 'bsm')),
             seconds=10., detail=details)

        # ---- wrong station identity is rejected at the delivery binding.
        goal.requestor_id = V.DEFAULT_STATION + 1
        assert not result(action.send_goal_async(goal)).accepted
        goal.requestor_id = V.DEFAULT_STATION

        # ---- unexpected subscriber / forbidden control endpoints / competing publisher.
        intrusions = [
            ('subscriber', lambda: observer.create_subscription(String, V.TARGETS['srm'], lambda _m: None, 10),
             observer.destroy_subscription, 'exactly the shadow coordinator'),
            ('set_stop', lambda: observer.create_service(SetStop, '/control/vehicle_cmd_gate/set_stop',
                                                         lambda q, s: s), observer.destroy_service, None),
            ('control_pub', lambda: observer.create_publisher(String, '/control/command/control_cmd', 10),
             observer.destroy_publisher, None),
            ('operational_srm', lambda: observer.create_subscription(String, '/v2x/srm', lambda _m: None, 10),
             observer.destroy_subscription, None),
            ('competing', lambda: observer.create_publisher(String, V.TARGETS['bsm'], 10),
             observer.destroy_publisher, None),
        ]
        refusal = {}
        for name, create, destroy, text in intrusions:
            wait(lambda: backend_status and not isolation_error(), seconds=15., detail=details)
            entity = create()
            try:
                wait(lambda: isolation_error() and (text is None or text in isolation_error()), detail=details)
                refusal[name] = isolation_error()
                assert not result(action.send_goal_async(goal)).accepted, name
            finally:
                destroy(entity)
        wait(lambda: backend_status and not isolation_error(), seconds=15., detail=details)

        # ---- the vehicle domain stayed untouched: no command, no synthetic data, no new endpoint.
        assert stop_calls == [] and trapped == [], (stop_calls, trapped)
        assert all(count == 0 for count in vehicle_seen.values()), vehicle_seen
        names = {n for n, _ in fixture.get_node_names_and_namespaces()}
        taps = {n for n in names if n.startswith(V.TAP_PREFIX)}
        assert len(taps) == 1 and names - taps <= {FIXTURE}, names
        for topic, _ in fixture.get_topic_names_and_types():
            for endpoint in fixture.get_publishers_info_by_topic(topic):
                assert endpoint.node_name == FIXTURE, (topic, endpoint.node_name)
            for endpoint in fixture.get_subscriptions_info_by_topic(topic):
                assert endpoint.node_name == FIXTURE or (endpoint.node_name in taps and topic in V.CONTEXT_TOPICS), \
                    (topic, endpoint.node_name)
        tap = next(iter(taps))
        assert fixture.get_client_names_and_types_by_node(tap, '/') == []
        assert fixture.get_service_names_and_types_by_node(tap, '/') == []
        assert fixture.get_publisher_names_and_types_by_node(tap, '/') == []

        # ---- nothing published in the replica domain can flow back into the vehicle domain.
        injectors = [observer.create_publisher(IsStopped, '/control/vehicle_cmd_gate/is_stopped', LATCHED),
                     observer.create_publisher(Odometry, P.LIVE['odom'], BEST_EFFORT),
                     observer.create_publisher(String, '/v2x/srm', 10),
                     observer.create_publisher(String, '/v2x/bsm', 10),
                     observer.create_publisher(DiagnosticArray, '/diagnostics', 10)]
        injected = Odometry()
        injected.pose.pose.position.x = -12345.
        try:
            for _ in range(20):
                injectors[0].publish(IsStopped(data=True, requested_sources=['REPLICA_BACKFLOW']))
                injectors[1].publish(injected)
                injectors[2].publish(String(data='REPLICA_BACKFLOW'))
                injectors[3].publish(String(data='REPLICA_BACKFLOW'))
                injectors[4].publish(DiagnosticArray())
                time.sleep(.05)
            wait(lambda: 'context mirror' in isolation_error() or 'Operational observation' in isolation_error()
                 or 'unapproved publishers' in isolation_error(), detail=details)
            time.sleep(1.)
        finally:
            for injector in injectors:
                observer.destroy_publisher(injector)
        assert backflow == [] and vehicle_seen['/v2x/srm'] == vehicle_seen['/v2x/bsm'] == 0
        assert vehicle_seen['/diagnostics'] == 0 and stop_calls == [] and trapped == []
        wait(lambda: backend_status and not isolation_error(), seconds=15., detail=details)

        # ---- watchdog ERROR stays in the replica domain: kill the shadow yield node only.
        def level(s):
            return s.level[0] if isinstance(s.level, (bytes, bytearray)) else int(s.level)
        yield_pid = int(re.search(r'\[emergency_yield-\d+\]: process started with pid \[(\d+)\]',
                                  (tmp_path/'coordinator.log').read_text()).group(1))
        os.kill(yield_pid, 9)
        wait(lambda: any(level(s) == 2 and 'watchdog' in s.name for d in replica_diag[-3:] for s in d.status),
             seconds=10., detail=details)
        watchdog_error = [s.message for d in replica_diag[-3:] for s in d.status if level(s) == 2][-1:]
        wait(lambda: 'heartbeat' in isolation_error() or 'emergency_yield' in isolation_error()
             or 'coordinator' in isolation_error(), detail=details)
        assert not result(action.send_goal_async(goal)).accepted
        time.sleep(1.)
        assert vehicle_seen['/diagnostics'] == 0 and stop_calls == [] and trapped == []

        # ---- relay loss fails closed: supervisor exits 1, mirror stops, delivery refuses.
        os.kill(relay_children[0], 9)
        relay.wait(timeout=10.)
        assert relay.returncode == 1
        wait(lambda: 'relay' in isolation_error().lower() or 'mirror' in isolation_error().lower(),
             detail=details)
        assert not result(action.send_goal_async(goal)).accepted
        report = dict(domains=dict(vehicle=VEHICLE, replica=REPLICA, shadow=SHADOW),
                      recommended_actions=recommended, executed_actions=executed,
                      last_known_encounter=encounter, input_stats=stats, delivered=sent,
                      synthetic_into_vehicle_domain=vehicle_seen, set_stop_calls=stop_calls, trapped=trapped,
                      intrusion_refusals=refusal, occupied_domain_refusal=occupied_message.strip()[-300:],
                      kernel_view=dict(fds=fds, tap_env={k: tap_env.get(k) for k in ('ROS_DOMAIN_ID', 'ROS_LOCALHOST_ONLY', 'CYCLONEDDS_URI')},
                                       mirror_env={k: mirror_env.get(k) for k in ('ROS_DOMAIN_ID', 'ROS_LOCALHOST_ONLY', 'CYCLONEDDS_URI')}),
                      backflow_into_vehicle=len(backflow), resources=resources, relay_loss_error=isolation_error(), watchdog_error=watchdog_error,
                      vehicle_diagnostics_after_watchdog_error=vehicle_seen['/diagnostics'],
                      replica_diagnostics=[[(s.name, level(s)) for s in d.status] for d in replica_diag[-3:]])
        (tmp_path/'vehicle_shadow_integration.json').write_text(json.dumps(report, indent=2, default=str))
        out = Path(os.environ.get('VEHICLE_SHADOW_REPORT', '')) if os.environ.get('VEHICLE_SHADOW_REPORT') else None
        if out:
            out.write_text(json.dumps(report, indent=2, default=str))
    finally:
        for name in ('panel_backend', 'coordinator', 'coordinator_with_uri', 'relay', 'relay_refused'):
            if name in processes:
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
