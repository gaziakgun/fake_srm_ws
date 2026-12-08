"""Test-only live context source, in its own process on explicit fixture domains."""
import argparse
import os
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry
from autoware_map_msgs.msg import LaneletMapBin, MapProjectorInfo
from autoware_planning_msgs.msg import LaneletRoute, LaneletSegment, LaneletPrimitive
from vehicle_test_tools.backend import LATCHED, BEST_EFFORT
from vehicle_test_tools import policy as P


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--domain', type=int, required=True)
    parser.add_argument('--map-bin', required=True)
    args = parser.parse_args()
    if args.domain not in range(192, 212) or args.domain % 2:
        parser.error('Only the explicit even fixture domains 192..210 are permitted')
    os.environ['ROS_LOCALHOST_ONLY'] = '1'
    os.environ.pop('CYCLONEDDS_URI', None)
    context = rclpy.context.Context()
    context.init(args=[], domain_id=args.domain)
    node = Node('live_vehicle_fixture_writer', context=context, enable_rosout=False)
    odom = node.create_publisher(Odometry, P.LIVE['odom'], BEST_EFFORT)
    def ego():
        msg = Odometry()
        msg.header.frame_id, msg.header.stamp = 'map', node.get_clock().now().to_msg()
        msg.pose.pose.position.x, msg.pose.pose.orientation.w = 200., 1.
        msg.twist.twist.linear.x = 5.
        odom.publish(msg)
    node.create_timer(.02, ego)
    map_pub = node.create_publisher(LaneletMapBin, P.LIVE['map'], LATCHED)
    map_pub.publish(deserialize_message(Path(args.map_bin).read_bytes(), LaneletMapBin))
    projector_pub = node.create_publisher(MapProjectorInfo, P.LIVE['projector'], LATCHED)
    projector = MapProjectorInfo()
    projector.projector_type, projector.vertical_datum = 'TransverseMercator', 'WGS84'
    projector.map_origin.latitude, projector.map_origin.longitude = 35., -85.
    projector.scale_factor = 1.
    projector_pub.publish(projector)
    route_pub = node.create_publisher(LaneletRoute, P.LIVE['route'], LATCHED)
    route = LaneletRoute()
    route.header.frame_id = 'map'
    segment = LaneletSegment()
    segment.preferred_primitive = LaneletPrimitive(id=1, primitive_type='lane')
    segment.primitives = [segment.preferred_primitive]
    route.segments = [segment]
    route_pub.publish(route)
    executor = rclpy.executors.SingleThreadedExecutor(context=context)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if context.ok(): context.shutdown()


if __name__ == '__main__':
    main()
