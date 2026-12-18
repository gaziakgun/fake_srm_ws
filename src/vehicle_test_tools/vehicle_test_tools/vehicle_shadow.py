"""Physical-vehicle SHADOW-only test contract (2026-12-11). Pure checks, no ROS endpoints.

Three DDS domains, never bridged by any DDS entity:

* VEHICLE (operational, e.g. 5 on XM1): joined only by the subscribe-only context tap,
  with the vehicle's own, unmodified DDS configuration. Nothing is ever published there.
* REPLICA (reserved test domain, localhost only): the context mirror republishes the
  tapped vehicle context; the independently launched shadow coordinator, the backend's
  live reader and the observation sink run here. Synthetic SRM/BSM exist only here, on
  dedicated topics, plus in the generator domain.
* SHADOW (reserved test domain, localhost only): the existing generator, evaluator, GUI and
  RViz (unchanged).

The only vehicle -> replica path is a one-way OS pipe from the tap to the mirror process.
No path leads from the replica or shadow domain back to the vehicle domain.
"""
import hashlib
import math
import re
from pathlib import Path

import yaml

from . import policy as P

# Dedicated observation topics in the REPLICA domain (never /v2x/srm or /v2x/bsm).
TARGETS = {'srm': P.ROOT + '/vehicle_shadow/observations/srm',
           'bsm': P.ROOT + '/vehicle_shadow/observations/bsm'}
RELAY_STATUS = P.ROOT + '/vehicle_shadow/relay_status'
DEFAULT_STATION = 0xf0000001
DEFAULT_REPLICA_DOMAIN = 192
OPERATIONAL_OBSERVATIONS = ('/v2x/srm', '/v2x/bsm')

# Vehicle context copied vehicle -> replica, under the original names (the replica domain
# contains no Autoware). (topic, type, latched). Order is the wire index: never reorder.
CONTEXT = (
    ('/localization/kinematic_state', 'nav_msgs/msg/Odometry', False),
    ('/planning/scenario_planning/trajectory', 'autoware_planning_msgs/msg/Trajectory', False),
    ('/planning/mission_planning/route', 'autoware_planning_msgs/msg/LaneletRoute', True),
    ('/map/vector_map', 'autoware_map_msgs/msg/LaneletMapBin', True),
    ('/map/map_projector_info', 'autoware_map_msgs/msg/MapProjectorInfo', True),
    ('/api/operation_mode/state', 'autoware_adapi_v1_msgs/msg/OperationModeState', True),
    ('/api/routing/state', 'autoware_adapi_v1_msgs/msg/RouteState', True),
    ('/control/vehicle_cmd_gate/is_stopped', 'tier4_control_msgs/msg/IsStopped', True),
)
CONTEXT_TOPICS = tuple(t for t, _, _ in CONTEXT)
GATE_TOPIC = '/control/vehicle_cmd_gate/is_stopped'   # relayed per trusted gate session (gate_identity.py)

# Interfaces through which anything could act on a vehicle. None may have a publisher or a
# server in the replica domain, and no replica node may hold a client of any service.
CONTROL_TOPICS = (
    '/planning/scenario_planning/max_velocity_candidates',
    '/planning/scenario_planning/clear_velocity_limit',
    '/planning/scenario_planning/lane_driving/behavior_planning/behavior_path_planner/input/lateral_offset',
    '/planning/planning_factors/v2x_emergency_yield',
    '/control/command/control_cmd', '/control/command/emergency_cmd',
)
CONTROL_SERVICES = (
    '/control/vehicle_cmd_gate/set_stop', '/api/routing/change_route_points', '/api/routing/change_route',
    '/api/routing/set_route', '/api/routing/set_route_points', '/api/routing/clear_route',
    '/api/operation_mode/change_to_autonomous', '/api/operation_mode/change_to_stop',
    '/planning/mission_planning/manual_lane_change_handler/set_preferred_lane',
    '/api/localization/initialize',
)

# Production profile this test input is derived from: cuip_v2x_emergency_yield 05ccd09
# (= 3e9a284) config/vehicle_shadow.yaml. Any other installed version refuses to start.
PRODUCTION_SHADOW_SHA256 = 'c4ce3b583eaf440fb1ed63ad55a5d01b613cdd09194fe8443254af0a51f70206'
TEST_INPUT = 'vehicle_shadow_test_input.yaml'
OVERRIDES = {'srm_topic': TARGETS['srm'], 'bsm_topic': TARGETS['bsm'],
             'station_id': DEFAULT_STATION, 'monitored_station_ids': [DEFAULT_STATION]}
# Optional SHADOW-only hypothetical evaluation in the real coordinator (cuip_v2x_emergency_yield
# hypothetical_shadow.py): the only other permitted difference, in a separate test input.
HYPOTHETICAL_TEST_INPUT = 'vehicle_shadow_hypothetical_test_input.yaml'
# The node refuses the switch unless ROS_DOMAIN_ID equals replica_domain: XM1's replica domain 192.
HYPOTHETICAL_OVERRIDES = {'shadow_evaluation': {'hypothetical_autonomy': True,
                                                'context_source_node': 'vehicle_test_context_mirror',
                                                'replica_domain': DEFAULT_REPLICA_DOMAIN}}

# Endpoints each approved replica node may own. Anything else fails closed.
COORDINATOR_PUBLISHERS = {'/v2x/emergency_yield/status', '/v2x/emergency_yield/heartbeat',
                          '/v2x/emergency_yield/shoulder_candidates',
                          '/v2x/emergency_yield/shadow/planning_factors',
                          '/v2x/emergency_yield/shadow/virtual_wall', '/rosout', '/parameter_events'}
# Latched stop-acknowledgment fault topic of the coordinator (cuip_v2x_emergency_yield >= 48912c7,
# stop_supervision.FAULT_TOPIC). Allowed for the coordinator node only, as exactly one String
# publisher; absent in 638e278. No other node and no other topic gain an exception.
COORDINATOR_FAULT_TOPIC = '/v2x/emergency_yield/faults'
SUPERVISOR_PUBLISHERS = {'/v2x/emergency_yield/supervisor/status', '/diagnostics', '/rosout',
                         '/parameter_events'}
ROS_INFRASTRUCTURE = {'/rosout', '/parameter_events'}
SINK_NODE = 'vehicle_test_vehicle_shadow_delivery'
MIRROR_NODE = 'vehicle_test_context_mirror'
TAP_PREFIX = '_vehicle_test_context_tap_'
OBSERVER_NODE = re.compile(r'(launch_ros_\d+|_ros2cli_\d+|_ros2cli_daemon_\d+_[0-9a-f]+)$')


def domains(vehicle, replica, shadow):
    """The operational domain is distinct from both reserved, localhost-only test domains."""
    for name, value in (('vehicle', vehicle), ('replica', replica), ('shadow', shadow)):
        if type(value) is not int or not 0 <= value <= 232:
            raise ValueError(f'{name} domain must be an integer in [0,232]')
    if len({vehicle, replica, shadow}) != 3:
        raise ValueError('Vehicle, replica and shadow domains must all differ')
    if replica < 128 or shadow < 128:
        raise ValueError('Replica and shadow domains must be reserved test domains in [128,232]')
    return vehicle, replica, shadow


def station_id(value):
    from .simulator_delivery import station_id as reserved
    return reserved(value)


def production_profile_path():
    from ament_index_python.packages import get_package_share_directory
    return Path(get_package_share_directory('cuip_v2x_emergency_yield'))/'config'/'vehicle_shadow.yaml'


def test_input_path(hypothetical=False):
    name = HYPOTHETICAL_TEST_INPUT if hypothetical else TEST_INPUT
    root = Path(__file__).resolve().parents[1]/'config'
    if not (root/name).exists():
        from ament_index_python.packages import get_package_share_directory
        root = Path(get_package_share_directory('vehicle_test_tools'))/'config'
    return root/name


def hypothetical_requested(path):
    """Whether a (verified) test input enables the coordinator's hypothetical evaluation."""
    return 'shadow_evaluation' in _parameters(path)


def _parameters(path):
    document = yaml.safe_load(Path(path).read_bytes())
    if not isinstance(document, dict) or set(document) != {'/**'} or set(document['/**']) != {'ros__parameters'}:
        raise ValueError(f'{path}: expected a single /** ros__parameters block')
    return document['/**']['ros__parameters']


def verify_test_input(path=None, production=None):
    """Fail closed unless the test input equals the installed, pinned production shadow
    profile except for the four observation-binding keys. Returns (path, sha256)."""
    path, production = Path(path or test_input_path()), Path(production or production_profile_path())
    if MIRROR_NODE != HYPOTHETICAL_OVERRIDES['shadow_evaluation']['context_source_node']:
        raise ValueError('Hypothetical context source must be the context mirror')
    digest = hashlib.sha256(production.read_bytes()).hexdigest()
    if digest != PRODUCTION_SHADOW_SHA256:
        raise ValueError(f'Installed production vehicle_shadow.yaml {digest[:12]} is not the reviewed '
                         f'{PRODUCTION_SHADOW_SHA256[:12]} (cuip_v2x_emergency_yield 05ccd09)')
    test, prod = _parameters(path), _parameters(production)
    expected = dict(prod, **OVERRIDES)
    if 'shadow_evaluation' in test:
        expected.update(HYPOTHETICAL_OVERRIDES)
    if test != expected:
        keys = sorted(k for k in set(test) | set(expected) if test.get(k) != expected.get(k))
        raise ValueError('Test input differs from the production shadow profile beyond the four '
                         'observation-binding keys (and the optional hypothetical-evaluation switch): '
                         + ', '.join(keys))
    if (test['deployment_profile'] != 'shadow' or test['execute_actions'] is not False
            or test['use_sim_time'] is not False):
        raise ValueError('Test input must be deployment_profile shadow, execute_actions false, use_sim_time false')
    if any(test[k] in OPERATIONAL_OBSERVATIONS for k in ('srm_topic', 'bsm_topic')):
        raise ValueError('Test input must not read operational /v2x/srm or /v2x/bsm')
    return path, hashlib.sha256(path.read_bytes()).hexdigest()


def coordinator_status_error(status, now_age_s, hypothetical=None):
    """The single replica coordinator must report SHADOW with no granted interface.
    ``hypothetical``: whether the verified test input enables the hypothetical evaluation
    (None: not checked). A coordinator that ignores the switch (older installed package) or
    reports it without being asked fails closed."""
    if not status or now_age_s is None or not math.isfinite(now_age_s) or now_age_s > 1.:
        return 'Shadow coordinator status unavailable or stale'
    if 'error' in status and len(status) == 1:
        return 'Shadow coordinator status malformed'
    authority = status.get('action_authority') or {}
    if (status.get('execution_mode') != 'shadow' or status.get('deployment_profile') != 'shadow'
            or status.get('execute_actions') is not False or authority.get('granted') != []
            or authority.get('execute_actions') is not False):
        return 'Replica coordinator is not a passive SHADOW coordinator (execution_mode/deployment_profile/authority)'
    if authority.get('violation_count') != 0:
        return 'Shadow coordinator reports refused command attempts (violation_count > 0)'
    if status.get('executed_action') != 'none':
        return 'Shadow coordinator reports an executed action'
    block = status.get('hypothetical_evaluation')
    if hypothetical is True and not (isinstance(block, dict) and block.get('enabled') is True):
        return ('Hypothetical evaluation was requested but the coordinator does not report it '
                '(installed cuip_v2x_emergency_yield predates it or ignored the switch)')
    if hypothetical is False and block is not None:
        return 'Coordinator reports a hypothetical evaluation that the ordinary test input does not enable'
    if block is not None:
        if (not isinstance(block, dict) or block.get('executed_action') != 'none'
                or not str(block.get('scope', '')).startswith('SHADOW')
                or block.get('context_source_node') != MIRROR_NODE):
            return 'Hypothetical evaluation block is not a passive SHADOW evaluation bound to the context mirror'
        if not block.get('available'):
            return 'Hypothetical evaluation unavailable: ' + str(block.get('unavailable_reason'))
    # The SRM binding is proven by the replica graph (the coordinator subscribes the dedicated
    # SRM topic and nothing uses /v2x/srm); the BSM binding is also reported in status.
    if (status.get('ev_classifier') or {}).get('bsm_topic') != TARGETS['bsm']:
        return 'Shadow coordinator BSM input is not the dedicated test topic'
    return ''


def relay_status_error(status, age_s, vehicle_domain, replica_domain):
    if not status or age_s is None or not math.isfinite(age_s) or age_s > 1.:
        return 'Vehicle context relay status unavailable or stale'
    if status.get('vehicle_domain') != vehicle_domain or status.get('replica_domain') != replica_domain:
        return 'Vehicle context relay domains differ from this test configuration'
    if not status.get('ok'):
        return 'Vehicle context relay: ' + str(status.get('error') or 'not ok')
    return ''


def context_publishers_error(node):
    """Every context topic is published only by the context mirror. The mirror withdraws the gate's
    is_stopped while the vehicle gate is not trusted (gate_identity.py): delivery then refuses."""
    for topic in CONTEXT_TOPICS:
        pubs = node.get_publishers_info_by_topic(topic)
        if topic == GATE_TOPIC and not pubs:
            return 'Vehicle gate state withdrawn by the context relay (vehicle gate not trusted): ' + topic
        if len(pubs) != 1 or pubs[0].node_name != MIRROR_NODE:
            return 'Vehicle context must come only from the context mirror: ' + topic
    return ''


def replica_graph_error(node, coordinator_status=None, coordinator_age=None, hypothetical=None):
    """Endpoint inventory of the replica domain. Read-only graph queries on ``node``."""
    names = [(n, ns) for n, ns in node.get_node_names_and_namespaces()]
    plain = [n for n, _ in names]
    for required in ('emergency_yield', 'emergency_yield_supervisor', MIRROR_NODE, SINK_NODE,
                     'vehicle_test_live_reader'):
        if plain.count(required) != 1:
            return f'Exactly one {required} is required in the replica domain (found {plain.count(required)})'
    approved = {'emergency_yield', 'emergency_yield_supervisor', MIRROR_NODE, SINK_NODE, 'vehicle_test_live_reader'}
    unknown = sorted(n for n in plain if n not in approved and not OBSERVER_NODE.fullmatch(n))
    if unknown:
        return 'Unapproved replica-domain nodes (bridges, Autoware, radio or second coordinator): ' + ', '.join(unknown)
    allowed = {'emergency_yield': COORDINATOR_PUBLISHERS | {COORDINATOR_FAULT_TOPIC},
               'emergency_yield_supervisor': SUPERVISOR_PUBLISHERS,
               MIRROR_NODE: set(CONTEXT_TOPICS) | {RELAY_STATUS}, SINK_NODE: set(TARGETS.values()),
               'vehicle_test_live_reader': set()}
    for name, ns in names:
        pubs = {t for t, _ in node.get_publisher_names_and_types_by_node(name, ns)}
        extra = pubs - allowed.get(name, ROS_INFRASTRUCTURE)
        if extra:
            return f'{name} has unapproved publishers: ' + ', '.join(sorted(extra))
        clients = node.get_client_names_and_types_by_node(name, ns)
        if clients:
            return f'{name} has service clients (no replica node may call a service): ' + ', '.join(c for c, _ in clients)
        if name in (MIRROR_NODE, SINK_NODE, 'vehicle_test_live_reader'):
            if node.get_service_names_and_types_by_node(name, ns):
                return f'{name} unexpectedly offers services'
    services = {s for s, _ in node.get_service_names_and_types()}
    present = sorted(services & set(CONTROL_SERVICES))
    if present:
        return 'Vehicle-control services exist in the replica domain: ' + ', '.join(present)
    for topic in CONTROL_TOPICS:
        if node.get_publishers_info_by_topic(topic):
            return 'Vehicle-control publisher in the replica domain: ' + topic
    for topic in OPERATIONAL_OBSERVATIONS:
        if node.get_publishers_info_by_topic(topic) or node.get_subscriptions_info_by_topic(topic):
            return 'Operational observation topic present in the replica domain: ' + topic
    error = context_publishers_error(node)
    if error:
        return error
    faults = node.get_publishers_info_by_topic(COORDINATOR_FAULT_TOPIC)
    if faults and (len(faults) != 1 or faults[0].node_name != 'emergency_yield'
                   or faults[0].topic_type != 'std_msgs/msg/String'):
        return ('Coordinator fault topic must have exactly the coordinator as its String publisher: '
                + COORDINATOR_FAULT_TOPIC + ' (' + ', '.join(f'{f.node_name} {f.topic_type}' for f in faults) + ')')
    for topic in TARGETS.values():
        pubs = node.get_publishers_info_by_topic(topic)
        if len(pubs) != 1 or pubs[0].node_name != SINK_NODE or pubs[0].topic_type != 'std_msgs/msg/String':
            return 'Competing or wrong-type publisher on dedicated observation topic: ' + topic
        subs = node.get_subscriptions_info_by_topic(topic)
        if [s.node_name for s in subs] != ['emergency_yield'] or subs[0].topic_type != 'std_msgs/msg/String':
            return ('Dedicated observation topic must have exactly the shadow coordinator as subscriber: '
                    + topic + ' (' + ', '.join(s.node_name for s in subs) + ')')
    if coordinator_status is not None or coordinator_age is not None:
        return coordinator_status_error(coordinator_status, coordinator_age, hypothetical)
    return ''
