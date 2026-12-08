"""Read-only, bounded deployment diagnostics. Never publishes or calls services."""
import argparse
import json
import os
import time

from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_check_compatible, QoSCompatibility
from rclpy.utilities import get_rmw_implementation_identifier
from std_msgs.msg import String
from .backend import Ingress, LATCHED, BEST_EFFORT
from .configuration import AlgorithmConfiguration
from .delivery import OperatingProfile, MODES
from .model import diagnostic_json
from . import policy as P

TYPES = {'odom': 'nav_msgs/msg/Odometry', 'route': 'autoware_planning_msgs/msg/LaneletRoute',
         'map': 'autoware_map_msgs/msg/LaneletMapBin', 'projector': 'autoware_map_msgs/msg/MapProjectorInfo'}


class Inspector(Node):
    def __init__(self, context):
        self._booting = True
        super().__init__('vehicle_test_inspector', context=context, enable_rosout=False,
                         start_parameter_services=False, use_global_arguments=False)
        self._booting = False
        if self._parameter_event_publisher:
            self.destroy_publisher(self._parameter_event_publisher)
            self._parameter_event_publisher = None
        self.received, self.receipts = {}, {}
        for topic in (P.STATUS, P.EVALUATION):
            self.create_subscription(String, topic, lambda m, t=topic: self.receive(t, m), LATCHED)

    def receive(self, topic, msg):
        self.received[topic], self.receipts[topic] = json.loads(msg.data), time.monotonic()

    def create_publisher(self, kind, topic, *args, **kwargs):
        if self._booting and topic == '/parameter_events':
            return super().create_publisher(kind, topic, *args, **kwargs)
        raise PermissionError('Preflight is read-only')

    def create_client(self, *_args, **_kwargs):
        raise PermissionError('Preflight cannot call services')

    def create_service(self, *_args, **_kwargs):
        raise PermissionError('Preflight cannot expose services')


def diagnose(ingress, inspector, live_domain, shadow_domain, configuration=None,
             expect_running=False, mode='shadow'):
    checks = []
    def check(name, ok, detail, warning=False):
        checks.append(dict(check=name, status='PASS' if ok else 'WARN' if warning else 'FAIL', detail=detail))
    actual = (ingress.context.get_domain_id(), inspector.context.get_domain_id())
    check('domains', actual == (live_domain, shadow_domain) and live_domain != shadow_domain,
          dict(requested=[live_domain, shadow_domain], actual=actual, shell_domain=os.getenv('ROS_DOMAIN_ID')))
    check('localhost_transport', os.getenv('ROS_LOCALHOST_ONLY') == '1' and not os.getenv('CYCLONEDDS_URI'),
          dict(localhost=os.getenv('ROS_LOCALHOST_ONLY'), custom_cyclone_config=bool(os.getenv('CYCLONEDDS_URI'))))
    rmw = get_rmw_implementation_identifier()
    check('rmw', rmw == 'rmw_cyclonedds_cpp', rmw)
    nodes = [n for n, _ in ingress.get_node_names_and_namespaces()]
    check('live_discovery', any(n != ingress.get_name() for n in nodes), nodes)
    for key, expected in TYPES.items():
        topic = P.LIVE[key]
        endpoints = ingress.get_publishers_info_by_topic(topic)
        check(key+'_publisher', bool(endpoints), topic)
        typed = [e for e in endpoints if e.topic_type == expected]
        check(key+'_type', bool(typed) and len(typed) == len(endpoints),
              dict(expected=expected, offered=[e.topic_type for e in endpoints]))
        requested = BEST_EFFORT if key == 'odom' else LATCHED
        resolved = [e for e in ingress.get_subscriptions_info_by_topic(topic)
                    if e.node_name == ingress.get_name() and e.topic_type == expected]
        if resolved:
            requested = resolved[0].qos_profile
        verdicts = [qos_check_compatible(e.qos_profile, requested) for e in typed]
        check(key+'_qos', bool(verdicts) and any(v[0] == QoSCompatibility.OK for v in verdicts),
              [{'publisher': e.node_name, 'compatibility': v[0].name, 'reason': v[1],
                'offered_reliability': e.qos_profile.reliability.name,
                'offered_durability': e.qos_profile.durability.name,
                'requested_reliability': requested.reliability.name,
                'requested_durability': requested.durability.name} for e, v in zip(typed, verdicts)],
              warning=bool(verdicts) and any(v[0] == QoSCompatibility.WARNING for v in verdicts))
    ego, world, _, _, error = ingress.snapshot()
    now = time.monotonic()
    try:
        if ego is None:
            raise ValueError('No localization received')
        ego.validate(now)
        check('localization_freshness', True, dict(receipt_age_s=now-ego.receipt, stamp_age_s=ego.stamp_age_s))
    except ValueError as exc:
        check('localization_freshness', False, str(exc))
    check('binary_map_decode', ingress.map_msg is not None and ingress.graph is not None,
          dict(lanelets=len(ingress.graph.lanes)) if ingress.graph else error or 'Actual LaneletMapBin decoding required')
    check('projector', ingress.projector is not None,
          ingress.projector.describe() if ingress.projector else error or 'No compatible TransverseMercator/WGS84 projector')
    try:
        if world is None:
            raise ValueError('Map/projector/active route unavailable')
        world.route(0.)
        check('active_route', True, world.route_ids)
    except (ValueError, KeyError, TypeError) as exc:
        check('active_route', False, str(exc))
    shadow_nodes = [n for n, _ in inspector.get_node_names_and_namespaces()]
    graph_error = P.graph_error(shadow_nodes, [t for t, _ in inspector.get_topic_names_and_types()])
    check('shadow_isolation', not graph_error, graph_error or shadow_nodes)
    check('read_only_live_reader', not list(ingress.publishers) and not list(ingress.clients) and not list(ingress.services),
          'Live diagnostic node has no surviving outbound endpoints')
    check('read_only_inspector', not list(inspector.publishers) and not list(inspector.clients) and not list(inspector.services),
          'Shadow diagnostic node has no outbound endpoints')
    if expect_running:
        check('shadow_discovery', {'vehicle_test_backend', 'vehicle_test_evaluator'} <= set(shadow_nodes), shadow_nodes)
        for topic in (P.STATUS, P.EVALUATION):
            age = now-inspector.receipts.get(topic, -float('inf'))
            check('fresh:'+topic, age <= 1., dict(receipt_age_s=age))
        from .evaluator import OBSERVATION_QOS
        profile = OperatingProfile(mode)
        for topic in (profile.srm, profile.bsm):
            publishers = inspector.get_publishers_info_by_topic(topic)
            subscriptions = inspector.get_subscriptions_info_by_topic(topic)
            check('observation_type:'+topic, bool(publishers) and bool(subscriptions) and
                  all(e.topic_type == 'std_msgs/msg/String' for e in publishers+subscriptions),
                  dict(publishers=[e.node_name for e in publishers], subscribers=[e.node_name for e in subscriptions]))
            pairs = [qos_check_compatible(pub.qos_profile, sub.qos_profile)
                     for pub in publishers for sub in subscriptions if sub.node_name == 'vehicle_test_evaluator']
            check('observation_qos:'+topic, bool(pairs) and any(v[0] == QoSCompatibility.OK for v in pairs),
                  [{'compatibility': v[0].name, 'reason': v[1]} for v in pairs],
                  warning=bool(pairs) and any(v[0] == QoSCompatibility.WARNING for v in pairs))
        evaluation = inspector.received.get(P.EVALUATION, {})
        backend = inspector.received.get(P.STATUS, {})
        check('evaluator_ready', evaluation.get('ready') is True, evaluation.get('error', 'No evaluator report'))
        check('operating_profile', evaluation.get('mode') == backend.get('mode') == mode,
              dict(requested=mode, backend=backend.get('mode'), evaluator=evaluation.get('mode')))
        if configuration:
            check('configuration_match', evaluation.get('configuration') == backend.get('configuration') == configuration.report(),
                  dict(expected=configuration.report(), backend=backend.get('configuration'),
                       evaluator=evaluation.get('configuration')))
    if configuration:
        check('production_configuration_loaded', bool(configuration.path), configuration.report(), warning=True)
        unsupported = configuration.report()['unsupported']
        check('configuration_unsupported', not unsupported, unsupported, warning=True)
    check('active_vehicle_interface', mode != 'active-closed-course',
          'Active vehicle delivery is permanently disabled; no checklist flag can authorize it')
    return diagnostic_json(dict(ok=not any(c['status'] == 'FAIL' for c in checks),
                                mode=mode, checks=checks, read_only=True))


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--live-domain', type=int, default=0)
    parser.add_argument('--shadow-domain', type=int, default=191)
    parser.add_argument('--timeout', type=float, default=5.)
    parser.add_argument('--params-file')
    parser.add_argument('--config-node', default='/emergency_yield')
    parser.add_argument('--allow-test-stations', action='store_true')
    parser.add_argument('--expect-running', action='store_true')
    parser.add_argument('--mode', choices=MODES, default='shadow')
    options = parser.parse_args(argv)
    P.domains(options.live_domain, options.shadow_domain)
    if not 0 < options.timeout <= 60:
        parser.error('--timeout must be in (0,60] seconds')
    configuration = AlgorithmConfiguration(options.params_file, options.config_node, options.allow_test_stations)
    os.environ['ROS_LOCALHOST_ONLY'] = '1'
    os.environ.pop('CYCLONEDDS_URI', None)
    live, shadow = Context(), Context()
    live.init(args=[], domain_id=options.live_domain)
    shadow.init(args=[], domain_id=options.shadow_domain)
    ingress, inspector = Ingress(live, diagnostic=True), Inspector(shadow)
    executors = [SingleThreadedExecutor(context=live), SingleThreadedExecutor(context=shadow)]
    executors[0].add_node(ingress)
    executors[1].add_node(inspector)
    try:
        deadline = time.monotonic()+options.timeout
        while time.monotonic() < deadline:
            for executor in executors:
                executor.spin_once(timeout_sec=.025)
        report = diagnose(ingress, inspector, options.live_domain, options.shadow_domain,
                          configuration, options.expect_running, options.mode)
        print(json.dumps(report, indent=2, allow_nan=False))
        return 0 if report['ok'] else 1
    finally:
        for executor in executors:
            executor.shutdown()
        for node in (inspector, ingress):
            node.destroy_node()
        for context in (shadow, live):
            if context.ok():
                context.shutdown()
