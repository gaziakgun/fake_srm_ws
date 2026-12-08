"""Fixed transport boundary. No production publishers, clients or configurable remaps."""
import re

ROOT = '/v2x_vehicle_test'
ACTION = ROOT + '/simulate_emergency_approach'
SRM = ROOT + '/observations/srm'
BSM = ROOT + '/observations/bsm'
SIM_SRM = ROOT + '/simulation/observations/srm'
SIM_BSM = ROOT + '/simulation/observations/bsm'
MARKERS = ROOT + '/markers'
STATUS = ROOT + '/status'
LEASE = ROOT + '/lease'
CLEAR = ROOT + '/clear_visualization'
EVALUATION = ROOT + '/evaluation'
CONTEXT_MARKERS = ROOT + '/context_markers'
MAP_MARKERS = ROOT + '/map_markers'
SHADOW_LIVE = {key: ROOT + '/live/' + key for key in ('odom', 'route', 'map', 'projector')}
LIVE = {
    'odom': '/localization/kinematic_state',
    'route': '/planning/mission_planning/route',
    'map': '/map/vector_map',
    'projector': '/map/map_projector_info',
    'operation_mode': '/api/operation_mode/state',
    'algorithm': '/v2x/emergency_yield/status',
    'heartbeat': '/v2x/emergency_yield/heartbeat',
    'watchdog': '/v2x/emergency_yield/supervisor/status',
    'velocity_limit': '/planning/scenario_planning/max_velocity',
    'lateral_offset': '/planning/scenario_planning/lane_driving/behavior_planning/behavior_path_planner/input/lateral_offset',
    'planning_factors': '/planning/planning_factors/v2x_emergency_yield',
}
SHADOW_NODES = {'vehicle_test_backend', 'vehicle_test_panel', 'vehicle_test_rviz',
                'vehicle_test_inspector', 'vehicle_test_evaluator'}


def domains(live, shadow, mode='shadow'):
    if mode not in ('shadow', 'simulation-validation'):
        raise ValueError('Only isolated shadow and simulation-validation modes are enabled')
    if type(live) is not int or type(shadow) is not int or not (0 <= live <= 232 and 0 <= shadow <= 232):
        raise ValueError('ROS domains must be integers in [0,232]')
    if live == shadow:
        raise ValueError('Live and shadow domains must differ')


def allowed_shadow_topic(topic):
    return topic == '/parameter_events' or topic.startswith(ROOT + '/')


def graph_error(nodes, topics):
    helpers = {n for n in nodes if 'vehicle_test_rviz' in nodes and
               re.fullmatch(r'transform_listener_impl_[0-9a-f]+', n)}
    unknown = sorted(set(nodes) - SHADOW_NODES - helpers)
    if unknown:
        return 'Unapproved shadow-domain nodes (including bridges): ' + ', '.join(unknown)
    forbidden = sorted(t for t in topics if not allowed_shadow_topic(t))
    if forbidden:
        return 'Non-test topics in shadow domain: ' + ', '.join(forbidden)
    return ''
