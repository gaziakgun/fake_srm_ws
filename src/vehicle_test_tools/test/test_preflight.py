"""Negative diagnostics use only explicit localhost fixture domains."""
import os
import time
import pytest
from rclpy.context import Context
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from std_srvs.srv import Trigger
from autoware_planning_msgs.msg import LaneletRoute
from autoware_map_msgs.msg import MapProjectorInfo
from vehicle_test_tools.backend import Ingress
from vehicle_test_tools.preflight import Inspector, diagnose
from vehicle_test_tools import policy as P


def test_read_only_preflight_rejects_bad_type_qos_stale_localization_and_bridge():
    os.environ['ROS_LOCALHOST_ONLY'] = '1'
    os.environ['RMW_IMPLEMENTATION'] = 'rmw_cyclonedds_cpp'
    os.environ.pop('CYCLONEDDS_URI', None)
    live, shadow = Context(), Context()
    live.init(args=[], domain_id=224)
    shadow.init(args=[], domain_id=225)
    ingress, inspector = Ingress(live), Inspector(shadow)
    fixture = Node('preflight_fixture', context=live, enable_rosout=False)
    bridge = Node('domain_bridge', context=shadow, enable_rosout=False)
    odom = fixture.create_publisher(Odometry, P.LIVE['odom'], 10)
    wrong_map = fixture.create_publisher(String, P.LIVE['map'], 10)
    route = fixture.create_publisher(LaneletRoute, P.LIVE['route'], 10)  # volatile is incompatible with latched reader
    projector = fixture.create_publisher(MapProjectorInfo, P.LIVE['projector'], 10)
    def stale():
        msg = Odometry()
        msg.header.frame_id, msg.pose.pose.orientation.w = 'map', 1.
        msg.header.stamp = fixture.get_clock().now().to_msg()
        msg.header.stamp.sec -= 2
        odom.publish(msg)
    fixture.create_timer(.05, stale)
    executors = [SingleThreadedExecutor(context=live), SingleThreadedExecutor(context=shadow)]
    executors[0].add_node(ingress)
    executors[0].add_node(fixture)
    executors[1].add_node(inspector)
    executors[1].add_node(bridge)
    try:
        deadline = time.monotonic()+.8
        while time.monotonic()<deadline:
            for ex in executors: ex.spin_once(timeout_sec=.01)
        report = diagnose(ingress, inspector, 224, 225)
        failed = {c['check'] for c in report['checks'] if c['status']=='FAIL'}
        assert {'map_type','route_qos','localization_freshness','binary_map_decode','projector','active_route','shadow_isolation'} <= failed
        assert not report['ok'] and report['read_only']
        assert not list(ingress.publishers) and not list(inspector.publishers)
        for reader in (ingress, inspector):
            with pytest.raises(PermissionError): reader.create_client(Trigger, '/control/vehicle_cmd_gate/set_stop')
            with pytest.raises(PermissionError): reader.create_publisher(String, '/v2x/bsm', 1)
        assert not diagnose(ingress, inspector, 224, 225, mode='active-closed-course')['ok']
    finally:
        for ex in executors: ex.shutdown()
        for node in (bridge, inspector, fixture, ingress): node.destroy_node()
        shadow.shutdown()
        live.shutdown()
