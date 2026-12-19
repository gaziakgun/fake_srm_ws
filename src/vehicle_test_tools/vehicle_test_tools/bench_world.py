"""BENCH ONLY — NO PHYSICAL VEHICLE. Synthetic world of the isolated stop-bridge bench (H2 S3).

A straight, flat, two-lane one-way road along +x in the map frame:

* ego lane (right): centre y = 0, lanelets EGO_BASE+k for x in [100 k, 100 (k+1)];
* passing lane (left): centre y = LANE_WIDTH, lanelets PASS_BASE+k; the synthetic ambulance overtakes
  in it (lateral offset +LANE_WIDTH from the ego lane centre).

The map is written as a Lanelet2 OSM file and loaded by the REAL installed autoware_lanelet2_map_loader,
which publishes /map/vector_map in the emulated vehicle domain exactly as Autoware does. Projection:
TransverseMercator at (35 N, 85 W), the same origin as the H1b and panel test fixtures. Nothing here
creates a ROS endpoint.
"""
from pathlib import Path

LANE_WIDTH = 3.5
SEGMENT_M = 100.
SEGMENTS = 40                       # 0 .. 4000 m
EGO_BASE, PASS_BASE = 1000, 2000
ORIGIN = dict(latitude=35., longitude=-85.)
EGO_START_X = 500.                  # route starts at x = 0: 500 m of mapped lane behind the ego
SPEED_LIMIT_KMH = 50
_NODE, _WAY = 100000, 200000


def projection():
    from fake_srm_generator.projection import TmercProjection
    return TmercProjection('TransverseMercator', 'WGS84', ORIGIN['latitude'], ORIGIN['longitude'], 1.)


def lanelet_id(lane, k):
    return (EGO_BASE if lane == 'ego' else PASS_BASE) + k


def osm_text():
    """Lanelet2 OSM of the road: three boundary lines (right edge, centre dashed, left edge)."""
    proj = projection()
    lines = {'right': -LANE_WIDTH / 2, 'centre': LANE_WIDTH / 2, 'left': 1.5 * LANE_WIDTH}
    nodes, ways, relations = [], [], []
    node_id = {}
    for li, (name, y) in enumerate(lines.items()):
        for k in range(SEGMENTS + 1):
            ident = _NODE + li * 1000 + k
            lat, lon = proj.inverse(k * SEGMENT_M, y)
            node_id[name, k] = ident
            nodes.append(f'<node id="{ident}" lat="{lat:.12f}" lon="{lon:.12f}"><tag k="ele" v="0"/></node>')
    way_id = {}
    for li, name in enumerate(lines):
        subtype = 'dashed' if name == 'centre' else 'solid'
        for k in range(SEGMENTS):
            ident = _WAY + li * 1000 + k
            way_id[name, k] = ident
            ways.append(f'<way id="{ident}"><nd ref="{node_id[name, k]}"/><nd ref="{node_id[name, k + 1]}"/>'
                        f'<tag k="type" v="line_thin"/><tag k="subtype" v="{subtype}"/></way>')
    for lane, (left, right) in (('ego', ('centre', 'right')), ('pass', ('left', 'centre'))):
        for k in range(SEGMENTS):
            relations.append(
                f'<relation id="{lanelet_id(lane, k)}"><member type="way" ref="{way_id[left, k]}" role="left"/>'
                f'<member type="way" ref="{way_id[right, k]}" role="right"/><tag k="type" v="lanelet"/>'
                f'<tag k="subtype" v="road"/><tag k="location" v="urban"/><tag k="one_way" v="yes"/>'
                f'<tag k="speed_limit" v="{SPEED_LIMIT_KMH}"/></relation>')
    return ('<?xml version="1.0"?><osm version="0.6" generator="vehicle_test_tools.bench_world">'
            + ''.join(nodes) + ''.join(ways) + ''.join(relations) + '</osm>')


def write_osm(directory):
    path = Path(directory) / 'bench_straight_two_lane.osm'
    path.write_text(osm_text())
    return path


def route_segments():
    """[(preferred ego-lane id, [ego id, passing id])] for every segment, in driving order."""
    return [(lanelet_id('ego', k), [lanelet_id('ego', k), lanelet_id('pass', k)]) for k in range(SEGMENTS)]


def route_message():
    from autoware_planning_msgs.msg import LaneletPrimitive, LaneletRoute, LaneletSegment
    route = LaneletRoute()
    route.header.frame_id = 'map'
    route.uuid.uuid[0] = 0xbe
    for preferred, primitives in route_segments():
        segment = LaneletSegment()
        segment.primitives = [LaneletPrimitive(id=i, primitive_type='lane') for i in primitives]
        segment.preferred_primitive = LaneletPrimitive(id=preferred, primitive_type='lane')
        route.segments.append(segment)
    route.start_pose.position.x = EGO_START_X
    route.start_pose.orientation.w = 1.
    route.goal_pose.position.x = SEGMENTS * SEGMENT_M - 10.
    route.goal_pose.orientation.w = 1.
    return route


def projector_message():
    from autoware_map_msgs.msg import MapProjectorInfo
    info = MapProjectorInfo(projector_type='TransverseMercator', vertical_datum='WGS84', scale_factor=1.)
    info.map_origin.latitude, info.map_origin.longitude = ORIGIN['latitude'], ORIGIN['longitude']
    return info


def map_loader_command(osm_path):
    """The real installed Autoware Lanelet2 map loader (publishes /map/vector_map, latched)."""
    from ament_index_python.packages import get_package_prefix
    exe = Path(get_package_prefix('autoware_map_loader')) / 'lib/autoware_map_loader/autoware_lanelet2_map_loader'
    return [str(exe), '--ros-args', '-r', '__node:=lanelet2_map_loader', '-r', '__ns:=/map',
            '-r', 'output/lanelet2_map:=/map/vector_map', '-r', 'input/map_projector_info:=/map/map_projector_info',
            '-p', f'lanelet2_map_path:={osm_path}', '-p', 'allow_unsupported_version:=true',
            '-p', 'center_line_resolution:=5.0', '-p', 'use_waypoints:=false']
