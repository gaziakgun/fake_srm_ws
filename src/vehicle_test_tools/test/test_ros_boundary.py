"""Actual DDS/action negative test, localhost domains 210/211; no Autoware or vehicle."""
import json
import os
import threading
import time
from dataclasses import replace

import pytest


def test_real_action_lifecycle_and_no_production_outputs(world):
    os.environ['ROS_LOCALHOST_ONLY'] = '1'
    os.environ['RMW_IMPLEMENTATION'] = 'rmw_cyclonedds_cpp'
    os.environ.pop('CYCLONEDDS_URI', None)
    from rclpy.context import Context
    from rclpy.node import Node
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.action import ActionClient
    from nav_msgs.msg import Odometry
    from std_msgs.msg import String
    from std_srvs.srv import Trigger
    from visualization_msgs.msg import MarkerArray, Marker
    from fake_srm_interfaces.action import SimulateEmergencyApproach
    from vehicle_test_tools.backend import Backend, Ingress, LATCHED, BEST_EFFORT
    from vehicle_test_tools import policy as P

    live, shadow = Context(), Context()
    live.init(args=[], domain_id=210)
    shadow.init(args=[], domain_id=211)
    nodes, executors, threads = [], [], []
    backend = None
    try:
        ingress = Ingress(live)
        fixture = Node('vehicle_test_fixture', context=live, enable_rosout=False)
        backend = Backend(shadow, ingress, require_evaluator=False)
        panel = Node('vehicle_test_panel', context=shadow, enable_rosout=False)
        nodes = [ingress, fixture, backend, panel]
        odom = fixture.create_publisher(Odometry, P.LIVE['odom'], 10)
        publish_enabled = [True]
        def publish_ego():
            if not publish_enabled[0]: return
            msg = Odometry()
            msg.header.frame_id = 'map'
            msg.header.stamp = fixture.get_clock().now().to_msg()
            msg.pose.pose.position.x = 200.
            msg.pose.pose.orientation.w = 1.
            msg.twist.twist.linear.x = 5.
            odom.publish(msg)
        fixture.create_timer(.05, publish_ego)
        with ingress.lock:
            ingress.world, ingress.graph = world, world.graph  # deterministic decoded live-map fixture
        observations, markers, statuses, forbidden = [], [], [], []
        panel.create_subscription(String, P.SRM, lambda m: observations.append(('srm', time.monotonic(), m.data)), BEST_EFFORT)
        panel.create_subscription(String, P.BSM, lambda m: observations.append(('bsm', time.monotonic(), m.data)), BEST_EFFORT)
        panel.create_subscription(MarkerArray, P.MARKERS, lambda m: markers.append(m), LATCHED)
        panel.create_subscription(String, P.STATUS, lambda m: statuses.append(json.loads(m.data)), LATCHED)
        for topic in ['/initialpose', '/v2x/srm', '/v2x/bsm', '/control/command/control_cmd',
                      '/planning/scenario_planning/max_velocity', P.LIVE['lateral_offset']]:
            fixture.create_subscription(String, topic, lambda m: forbidden.append(m), 10)
        # Deliberately expose forbidden services. Backend must never create a client or call them.
        for service in ['/api/routing/clear_route', '/api/routing/set_route_points',
                        '/api/localization/initialize', '/api/operation_mode/change_to_autonomous',
                        '/v2x/emergency_yield/confirm_resume', '/emergency_yield/release_yield',
                        '/control/vehicle_cmd_gate/set_stop']:
            def trip(_req, resp):
                forbidden.append(True)
                resp.success = True
                return resp
            fixture.create_service(Trigger, service, trip)
        lease = panel.create_publisher(String, P.LEASE, 10)
        leasing = [True]
        def pulse():
            if leasing[0]: lease.publish(String(data='4026531841'))
        panel.create_timer(.1, pulse)
        action = ActionClient(panel, SimulateEmergencyApproach, P.ACTION)
        for ctx, group in [(live, [ingress, fixture]), (shadow, [backend, panel])]:
            ex = MultiThreadedExecutor(num_threads=5, context=ctx)
            for node in group: ex.add_node(node)
            thread = threading.Thread(target=ex.spin, daemon=True)
            executors.append(ex)
            thread.start()
            threads.append(thread)

        def wait(predicate, seconds=8):
            end = time.monotonic()+seconds
            while time.monotonic() < end:
                if predicate(): return
                time.sleep(.02)
            raise AssertionError(f'Timed out; engine={backend.engine.state}: {backend.engine.reason}')
        def result(f):
            wait(f.done)
            return f.result()
        wait(lambda: ingress.ego is not None and action.server_is_ready() and statuses)
        wait(lambda: not backend.engine.isolation_error and backend.engine.lease_time > 0)
        for kind in ['publish', 'client', 'service']:
            with pytest.raises(PermissionError):
                if kind == 'publish': ingress.create_publisher(String, '/v2x/srm', 1)
                elif kind == 'client': ingress.create_client(Trigger, '/api/routing/clear_route')
                else: ingress.create_service(Trigger, '/emergency_yield/release_yield', lambda a,b:b)
        with pytest.raises(PermissionError):
            backend.create_publisher(String, '/planning/scenario_planning/max_velocity', 10)
        with pytest.raises(PermissionError):
            backend.create_client(Trigger, '/emergency_yield/release_yield')

        def goal(format='both', duration=10.):
            g = SimulateEmergencyApproach.Goal()
            g.scenario, g.requestor_id = 'behind', 4026531841
            g.initial_gap_m, g.ambulance_speed_mps = 100., 15.
            g.publish_rate_hz, g.max_duration_s, g.pass_distance_m = 10., duration, 200.
            g.bsm_accuracy_m, g.response_type, g.output_format = .3, 'emergency', format
            return g
        for format, expected in [('srm', {'srm'}), ('bsm', {'bsm'}), ('both', {'srm', 'bsm'})]:
            observations.clear()
            h = result(action.send_goal_async(goal(format)))
            assert h.accepted, backend.engine.reason
            wait(lambda: len(observations) >= 4)
            duplicate = result(action.send_goal_async(goal()))
            assert not duplicate.accepted
            assert {m[0] for m in observations} == expected
            done = h.get_result_async()
            cancelled = result(h.cancel_goal_async())
            assert cancelled.goals_canceling
            assert result(done).status == 5  # STATUS_CANCELED: underlying action really canceled
            assert backend.shadow_algorithm is None
            assert not backend.engine.latest['active']
            time.sleep(.2)  # drain DDS, then prove publication remains stopped
            count = len(observations)
            time.sleep(.25)
            assert len(observations) == count
            wait(lambda: markers and any(m.action == Marker.DELETEALL for m in markers[-1].markers))
        # Explicit hard scenario timeout.
        h = result(action.send_goal_async(goal(duration=.3)))
        assert h.accepted
        assert result(h.get_result_async()).result.message == 'Scenario duration reached'
        # Panel loss must stop publication even though backend and localization continue.
        h = result(action.send_goal_async(goal()))
        assert h.accepted
        leasing[0] = False
        assert 'lease expired' in result(h.get_result_async()).result.message
        leasing[0] = True
        time.sleep(.2)
        # An unexpected domain bridge locks startup and terminates a running test.
        h = result(action.send_goal_async(goal()))
        assert h.accepted
        intruder = Node('domain_bridge', context=shadow, enable_rosout=False)
        nodes.append(intruder)
        assert 'Unapproved' in result(h.get_result_async()).result.message
        intruder.destroy_node()
        nodes.remove(intruder)
        wait(lambda: not backend.verify_isolation())
        h = result(action.send_goal_async(goal()))
        assert h.accepted
        publish_enabled[0] = False
        assert 'stale localization' in result(h.get_result_async()).result.message
        publish_enabled[0] = True
        time.sleep(.15)
        h = result(action.send_goal_async(goal()))
        assert h.accepted
        backend.shutting_down = True
        assert 'Backend disconnected' in result(h.get_result_async()).result.message
        assert not forbidden
        assert not list(ingress.publishers) and not list(ingress.clients) and not list(ingress.services)
        assert not list(backend.clients)
        assert all(p.topic_name in [P.SRM, P.BSM, P.MARKERS, P.STATUS, P.CONTEXT_MARKERS, P.MAP_MARKERS, *P.SHADOW_LIVE.values(), '/parameter_events'] for p in backend.publishers)
        live_outputs = []
        for topic, _ in fixture.get_topic_names_and_types():
            for info in fixture.get_publishers_info_by_topic(topic):
                if info.node_name in ('vehicle_test_live_reader', 'vehicle_test_backend'):
                    live_outputs.append(topic)
        assert live_outputs == []
    finally:
        if backend:
            backend.shutting_down = True
            with backend.lock:
                backend.engine.finish('test teardown', canceled=True)
        for ex in reversed(executors): ex.shutdown(timeout_sec=3.)
        for node in reversed(nodes): node.destroy_node()
        for ctx in [shadow, live]:
            if ctx.ok(): ctx.shutdown()
