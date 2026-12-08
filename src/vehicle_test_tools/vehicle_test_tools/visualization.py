"""Display-only map-frame geometry. Never produces TF, perception or planner input."""
import math
from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker, MarkerArray


def line(points, namespace, ident, stamp, color, width=.12, z=0.):
    m = Marker()
    m.header.frame_id, m.header.stamp = 'map', stamp
    m.ns, m.id, m.type = namespace, ident, Marker.LINE_STRIP
    m.pose.orientation.w, m.scale.x = 1., width
    m.color.r, m.color.g, m.color.b, m.color.a = color
    m.points = [Point(x=float(x), y=float(y), z=float(z)) for x, y in points]
    return m


def map_markers(world, stamp, z=0.):
    result = MarkerArray(markers=[Marker(action=Marker.DELETEALL)])
    if world is None:
        return result
    for i, lane in enumerate(world.graph.lanes.values()):
        for j, edge in enumerate((lane.left, lane.right)):
            result.markers.append(line(edge, 'LIVE_LANELET_MAP', 2*i+j, stamp, (.6, .6, .6, .8), z=z))
    for i, ident in enumerate(world.route_ids):
        if ident in world.graph.lanes:
            result.markers.append(line(world.graph.lanes[ident].center, 'LIVE_ACTIVE_ROUTE', i,
                                       stamp, (.1, .8, 1., 1.), .4, z))
    return result


def context_markers(world, ego, stamp):
    result = MarkerArray(markers=[Marker(action=Marker.DELETEALL)])
    if world is None or ego is None:
        return result
    m = Marker()
    m.header.frame_id, m.header.stamp = 'map', stamp
    m.ns, m.id, m.type = 'LIVE_EGO_POSE', 0, Marker.ARROW
    m.pose.position.x, m.pose.position.y, m.pose.position.z = ego.x, ego.y, ego.z
    m.pose.orientation.z, m.pose.orientation.w = math.sin(ego.yaw/2), math.cos(ego.yaw/2)
    m.scale.x, m.scale.y, m.scale.z = 4., 1., 1.
    m.color.r, m.color.g, m.color.b, m.color.a = .2, 1., .2, 1.
    m.lifetime.sec = 1
    result.markers.append(m)
    return result
