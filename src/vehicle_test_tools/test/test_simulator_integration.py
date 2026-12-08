"""Actual yield + supervisor and Autoware planning-simulator executables.

The test fixture, representing the independent operator/planning environment,
owns initial pose, mission, operation state, trajectory and a simulated stop gate.
The panel/transport owns none of these. Only localhost test domains 160..165.
"""
import json
import os
from pathlib import Path
import subprocess
import signal
import sys
import threading
import time

import pytest
import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from rclpy.context import Context
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from rclpy.action import ActionClient
from rclpy.serialization import deserialize_message
from std_msgs.msg import String
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from visualization_msgs.msg import MarkerArray, Marker
from autoware_map_msgs.msg import LaneletMapBin, MapProjectorInfo
from autoware_planning_msgs.msg import LaneletRoute, LaneletSegment, LaneletPrimitive, Trajectory, TrajectoryPoint
from autoware_adapi_v1_msgs.msg import OperationModeState, RouteState
from autoware_control_msgs.msg import Control
from tier4_control_msgs.msg import IsStopped
from tier4_control_msgs.srv import SetStop
from std_srvs.srv import Trigger
from fake_srm_interfaces.action import SimulateEmergencyApproach
from vehicle_test_tools.backend import LATCHED, BEST_EFFORT
from vehicle_test_tools.evaluator import OBSERVATION_QOS
from vehicle_test_tools import policy as P
from vehicle_test_tools.simulator_delivery import TOPICS, SOURCES, DEFAULT_STATION
from test_ros_e2e import binary_context, wait, result



def stop_test_group(process):
    """Stop only the process group created by this simulator test."""
    for sig, timeout in [
        (signal.SIGINT, 5.0),
        (signal.SIGTERM, 3.0),
        (signal.SIGKILL, 3.0),
    ]:
        try:
            os.killpg(process.pid, sig)
        except ProcessLookupError:
            process.wait(timeout=3.0)
            return

        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            process.poll()
            try:
                os.killpg(process.pid, 0)
            except ProcessLookupError:
                process.wait(timeout=3.0)
                return
            time.sleep(0.05)

    raise RuntimeError(f"Test process group {process.pid} did not exit")


@pytest.mark.parametrize('format', ['srm','bsm','both'])
def test_existing_yield_receives_observations_in_planning_simulator(binary_context, tmp_path, format):
    data, projector, _ = binary_context
    live_id=160+2*['srm','bsm','both'].index(format)
    shadow_id=live_id+1
    live,shadow=Context(),Context()
    live.init(args=[],domain_id=live_id)
    shadow.init(args=[],domain_id=shadow_id)
    fixture=Node('independent_simulator_operator_fixture',context=live,enable_rosout=False)
    panel=Node('vehicle_test_panel',context=shadow,enable_rosout=False,start_parameter_services=False)
    states,backend_status,odometry,markers=[],[],[],[]
    inputs={s:[] for s in TOPICS}
    outputs={s:[] for s in TOPICS}
    for source,topic in TOPICS.items():
        fixture.create_subscription(String,topic,lambda m,s=source: outputs[s].append(m.data),OBSERVATION_QOS)
        panel.create_subscription(String,SOURCES[source],lambda m,s=source: inputs[s].append(m.data),OBSERVATION_QOS)
    fixture.create_subscription(String,P.LIVE['algorithm'],lambda m: states.append(json.loads(m.data)),LATCHED)
    fixture.create_subscription(Odometry,P.LIVE['odom'],odometry.append,BEST_EFFORT)
    panel.create_subscription(String,P.STATUS,lambda m: backend_status.append(json.loads(m.data)),LATCHED)
    panel.create_subscription(MarkerArray,P.MARKERS,markers.append,LATCHED)
    info=fixture.create_publisher(MapProjectorInfo,P.LIVE['projector'],LATCHED)
    vector=fixture.create_publisher(LaneletMapBin,P.LIVE['map'],LATCHED)
    route_pub=fixture.create_publisher(LaneletRoute,P.LIVE['route'],LATCHED)
    route_state=fixture.create_publisher(RouteState,'/api/routing/state',LATCHED)
    mode=fixture.create_publisher(OperationModeState,'/api/operation_mode/state',LATCHED)
    gate=fixture.create_publisher(IsStopped,'/control/vehicle_cmd_gate/is_stopped',LATCHED)
    initial=fixture.create_publisher(PoseWithCovarianceStamped,'/initialpose3d',10)
    control=fixture.create_publisher(Control,'/control/command/control_cmd',10)
    trajectory=fixture.create_publisher(Trajectory,'/planning/scenario_planning/trajectory',10)
    requests=[]
    owners=set()
    def stop_request(req,res):
        requests.append((time.monotonic(),req.stop,req.request_source))
        if req.stop: owners.add(req.request_source)
        else: owners.discard(req.request_source)
        gate.publish(IsStopped(data=bool(owners),requested_sources=sorted(owners)))
        res.status.success=True
        return res
    fixture.create_service(SetStop,'/control/vehicle_cmd_gate/set_stop',stop_request)
    forbidden=[]
    for topic in ['/api/routing/clear_route','/api/routing/set_route_points','/api/localization/initialize',
                  '/api/operation_mode/change_to_autonomous','/api/operation_mode/change_to_stop',
                  '/v2x/emergency_yield/confirm_resume','/emergency_yield/release_yield']:
        def trip(req,res):
            forbidden.append(True)
            return res
        fixture.create_service(Trigger,topic,trip)
    route=LaneletRoute()
    route.header.frame_id='map'
    route.uuid.uuid[0]=1
    segment=LaneletSegment()
    segment.preferred_primitive=LaneletPrimitive(id=1,primitive_type='lane')
    segment.primitives=[segment.preferred_primitive]
    route.segments=[segment]
    route.goal_pose.position.x=900.
    route.goal_pose.orientation.w=1.
    map_msg=deserialize_message(data,LaneletMapBin)
    def context():
        info.publish(projector)
        vector.publish(map_msg)
        route_pub.publish(route)
        route_state.publish(RouteState(state=RouteState.SET))
        mode.publish(OperationModeState(mode=OperationModeState.AUTONOMOUS,
            is_autoware_control_enabled=True,is_autonomous_mode_available=True))
        gate.publish(IsStopped(data=bool(owners),requested_sources=sorted(owners)))
    fixture.create_timer(.2,context)
    def drive():
        stamp=fixture.get_clock().now().to_msg()
        command=Control()
        command.stamp=stamp
        command.longitudinal.velocity=0. if owners else 5.
        control.publish(command)
        path=Trajectory()
        path.header.frame_id,path.header.stamp='map',stamp
        x=odometry[-1].pose.pose.position.x if odometry else 200.
        for delta in (0.,10.,30.,60.,100.):
            point=TrajectoryPoint()
            point.pose.position.x=x+delta
            point.pose.orientation.w=1.
            point.longitudinal_velocity_mps=0. if owners else 5.
            path.points.append(point)
        trajectory.publish(path)
    fixture.create_timer(.025,drive)
    lease=panel.create_publisher(String,P.LEASE,10)
    panel.create_timer(.1,lambda: lease.publish(String(data=str(DEFAULT_STATION))))
    action=ActionClient(panel,SimulateEmergencyApproach,P.ACTION)
    executors=[]
    for ctx,node in [(live,fixture),(shadow,panel)]:
        ex=MultiThreadedExecutor(context=ctx,num_threads=3)
        ex.add_node(node)
        executors.append(ex)
        threading.Thread(target=ex.spin,daemon=True).start()
    params=Path(get_package_share_directory('vehicle_test_tools'))/'config/simulator_yield_input.yaml'
    processes,logs=[],[]
    def start(name,args,domain):
        log=(tmp_path/(name+'.log')).open('w')
        logs.append(log)
        proc=subprocess.Popen(args,stdout=log,stderr=log,start_new_session=True,env=dict(os.environ,ROS_DOMAIN_ID=str(domain),ROS_LOCALHOST_ONLY='1'))
        processes.append(proc)
        return proc
    def details():
        return dict(backend=[{k:s.get(k) for k in ('state','reason','isolation_error','simulator_delivery')} for s in backend_status[-1:]],
                    yield_status=[{k:s.get(k) for k in ('state','reason','error','ev_classifier')} for s in states[-1:]],
                    logs={p.name:p.read_text()[-6000:] for p in tmp_path.glob('*.log')})
    try:
        prefix=Path(get_package_prefix('autoware_simple_planning_simulator'))
        vehicle=Path(get_package_share_directory('pacifica_vehicle_description'))/'config/vehicle_info.param.yaml'
        start('planning_simulator',[str(prefix/'lib/autoware_simple_planning_simulator/autoware_simple_planning_simulator_node'),
            '--ros-args','--params-file',str(vehicle),'-p','initial_engage_state:=true',
            '-p','use_sim_time:=false','-p','origin_frame_id:=map','-p','vehicle_model_type:=IDEAL_STEER_VEL',
            '-r','output/odometry:=/localization/kinematic_state','-r','input/initialpose:=/initialpose3d',
            '-r','input/vector_map:=/map/vector_map','-r','input/ackermann_control_command:=/control/command/control_cmd'],live_id)
        wait(lambda: initial.get_subscription_count()>0,detail=details)
        pose=PoseWithCovarianceStamped()
        pose.header.frame_id='map'
        pose.pose.pose.position.x=200.
        pose.pose.pose.orientation.w=1.
        initial.publish(pose)  # independent operator setup, before panel processes exist
        wait(lambda: odometry and odometry[-1].pose.pose.position.x>=200.,detail=details)
        start('yield',['ros2','launch','cuip_v2x_emergency_yield','emergency_yield.launch.py',
                      'params_file:='+str(params),'execute_actions:=true','use_sim_time:=false'],live_id)
        wait(lambda: states and states[-1]['ev_classifier'].get('available'),seconds=15.,detail=details)
        common=['--mode','simulation-validation','--live-domain',str(live_id),'--shadow-domain',str(shadow_id),
                '--params-file',str(params)]
        for module,extra in [('evaluator',[]),('backend',['--simulator-delivery','--station-id',hex(DEFAULT_STATION)])]:
            start(module,[sys.executable,'-c',f'from vehicle_test_tools.{module} import main; main()']+common+extra,shadow_id)
        wait(lambda: backend_status and backend_status[-1]['isolation_verified']
             and backend_status[-1]['evaluator'].get('ready') and action.server_is_ready(),seconds=15.,detail=details)
        for topic in TOPICS.values():
            endpoints=fixture.get_subscriptions_info_by_topic(topic)
            assert any(e.node_name=='emergency_yield' and e.qos_profile.depth==20 for e in endpoints)
        goal=SimulateEmergencyApproach.Goal()
        goal.scenario,goal.requestor_id,goal.output_format='behind',DEFAULT_STATION,format
        goal.initial_gap_m,goal.ambulance_speed_mps=100.,15.
        goal.publish_rate_hz,goal.max_duration_s,goal.pass_distance_m=10.,30.,200.
        goal.bsm_accuracy_m,goal.response_type=.3,'emergency'
        handle=result(action.send_goal_async(goal))
        assert handle.accepted,details()
        expected={'srm','bsm'} if format=='both' else {format}
        wait(lambda: all(len(outputs[s])>=15 for s in expected),detail=details)
        wait(lambda: any(t['cls']=='BEHIND_APPROACHING' for s in states for t in s['ev_classifier'].get('tracks',[])),detail=details)
        wait(lambda: requests and odometry[-1].twist.twist.linear.x<.15,detail=details)
        assert all(r[1] and r[2]=='cuip_v2x_emergency_yield' for r in requests)
        stats=states[-1]['ev_classifier']['input_stats']
        assert {s for s in TOPICS if stats[s]['accepted']} == expected
        for source in expected:
            assert set(outputs[source]) <= set(inputs[source])  # unchanged exact JSON bytes
            assert stats[source]['accepted']>=10
        assert all(not outputs[s] for s in set(TOPICS)-expected)
        owners_before=set(owners)
        assert result(handle.cancel_goal_async()).goals_canceling
        assert result(handle.get_result_async()).status==5
        wait(lambda: markers and any(m.action==Marker.DELETEALL for m in markers[-1].markers))
        time.sleep(.3)
        counts={s:len(v) for s,v in outputs.items()}
        time.sleep(.5)
        assert counts=={s:len(v) for s,v in outputs.items()}
        wait(lambda: states[-1]['ev_classifier']['tracks'] and all(
            not t['inputs']['sources'][s]['fresh'] and t['inputs']['sources'][s]['age_s']>1.
            for t in states[-1]['ev_classifier']['tracks'] for s in expected),detail=details)
        assert owners==owners_before and not forbidden
        # A mismatched scenario is rejected at the delivery binding boundary.
        goal.requestor_id=DEFAULT_STATION+1
        assert not result(action.send_goal_async(goal)).accepted
        # Verify competing publisher detection without injecting messages.
        for source in expected:
            wrong = fixture.create_publisher(
                String, TOPICS[source], BEST_EFFORT)
            try:
                wait(lambda: backend_status and
                     'Competing or wrong-type observation publisher'
                     in backend_status[-1].get('isolation_error', ''),
                     detail=details)
            finally:
                fixture.destroy_publisher(wrong)
        # Endpoint inventory catches any panel-originated command, irrespective of type.
        permitted=set(TOPICS.values())
        panel_names={'vehicle_test_backend','vehicle_test_live_reader','vehicle_test_evaluator',
                     'vehicle_test_panel','vehicle_test_simulator_delivery'}
        delivered=[]
        for topic,_ in fixture.get_topic_names_and_types():
            for endpoint in fixture.get_publishers_info_by_topic(topic):
                if endpoint.node_name in panel_names:
                    assert endpoint.node_name=='vehicle_test_simulator_delivery' and topic in permitted,(topic,endpoint.node_name)
                    delivered.append(topic)
        assert set(delivered)==permitted
        assert not forbidden
        report=dict(format=format,station_id=DEFAULT_STATION,source_counts={s:len(v) for s,v in inputs.items()},
                    target_counts=counts,classification='BEHIND_APPROACHING',
                    original_payloads_preserved=True,stop_requests=requests,simulator_stopped=True,
                    cancellation=True,source_timeout=True,station_mismatch_rejected=True,
                    panel_live_publishers=delivered,algorithm_input_stats=states[-1]['ev_classifier']['input_stats'])
        (tmp_path/'integration_result.json').write_text(json.dumps(report,indent=2))
    finally:
        for process in reversed(processes): stop_test_group(process)
        for log in logs: log.close()
        for ex in reversed(executors): ex.shutdown(timeout_sec=3.)
        panel.destroy_node()
        fixture.destroy_node()
        shadow.shutdown()
        live.shutdown()
