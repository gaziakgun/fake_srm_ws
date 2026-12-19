"""Two DDS contexts: subscription-only live ingress and a closed shadow-domain server."""
import argparse
from dataclasses import asdict
import json
import math
import os
import signal
import threading
import time

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.context import Context
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rosidl_runtime_py.convert import message_to_ordereddict
from nav_msgs.msg import Odometry
from autoware_map_msgs.msg import LaneletMapBin, MapProjectorInfo
from autoware_planning_msgs.msg import LaneletRoute
from autoware_adapi_v1_msgs.msg import OperationModeState
from autoware_internal_planning_msgs.msg import VelocityLimit, PlanningFactorArray
from tier4_planning_msgs.msg import LateralOffset
from std_msgs.msg import String
from std_srvs.srv import Trigger
from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import Point
from fake_srm_interfaces.action import SimulateEmergencyApproach
from fake_srm_generator.projection import TmercProjection
from . import policy as P
from .model import ACTIVE, Config, Ego, Engine, World, diagnostic_json
from .configuration import AlgorithmConfiguration
from .delivery import OperatingProfile, ShadowDelivery, FAULTS

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                    durability=DurabilityPolicy.TRANSIENT_LOCAL)
BEST_EFFORT = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)


class Ingress(Node):
    """No service clients/servers or publishers survive initialization on the live domain."""
    def __init__(self, context, shadow=False, diagnostic=False):
        self.topics = P.SHADOW_LIVE if shadow else P.LIVE
        self.raw = {}
        self.odom_copy = None
        self._booting = True
        super().__init__('vehicle_test_evaluator' if shadow else 'vehicle_test_preflight_live_reader' if diagnostic else 'vehicle_test_live_reader', context=context, enable_rosout=False,
                         start_parameter_services=False, use_global_arguments=False)
        self._booting = False
        # rclpy unconditionally creates a parameter-event publisher. Remove it.
        if self._parameter_event_publisher:
            self.destroy_publisher(self._parameter_event_publisher)
            self._parameter_event_publisher = None
        self.lock = threading.RLock()
        self.ego, self.world, self.map_msg, self.route_msg, self.projector = None, None, None, None, None
        self.graph, self.version, self.error = None, 0, ''
        self.observed, self.receipts = {}, {}
        self.status_hook = None   # vehicle shadow: per-scenario record of the real coordinator status
        self.create_subscription(Odometry, self.topics['odom'], self.on_odom, BEST_EFFORT)
        self.create_subscription(LaneletRoute, self.topics['route'], self.on_route, LATCHED)
        self.create_subscription(LaneletMapBin, self.topics['map'], self.on_map, LATCHED)
        self.create_subscription(MapProjectorInfo, self.topics['projector'], self.on_projector, LATCHED)
        for key, kind, qos in [('operation_mode', OperationModeState, LATCHED),
                ('algorithm', String, 10), ('heartbeat', String, 10), ('watchdog', String, LATCHED),
                ('velocity_limit', VelocityLimit, LATCHED), ('lateral_offset', LateralOffset, 10),
                ('planning_factors', PlanningFactorArray, 10)] if not shadow else []:
            self.create_subscription(kind, P.LIVE[key], lambda msg, k=key: self.on_monitor(k, msg), qos)

    def create_publisher(self, kind, topic, *args, **kwargs):
        if self._booting and topic == '/parameter_events':
            return super().create_publisher(kind, topic, *args, **kwargs)
        raise PermissionError('Live ingress is subscription-only: publishers are prohibited')

    def create_client(self, *_args, **_kwargs):
        raise PermissionError('Live ingress cannot call services')

    def create_service(self, *_args, **_kwargs):
        raise PermissionError('Live ingress cannot expose services')

    def create_subscription(self, kind, topic, *args, **kwargs):
        if topic not in self.topics.values():
            raise PermissionError('Live subscription is not on the fixed read-only allowlist')
        return super().create_subscription(kind, topic, *args, **kwargs)

    def on_monitor(self, key, msg):
        with self.lock:
            try:
                self.observed[key] = json.loads(msg.data) if isinstance(msg, String) else message_to_ordereddict(msg)
            except (ValueError, TypeError):
                self.observed[key] = {'error': 'Malformed live status'}
            self.receipts[key] = time.monotonic()
            observed = self.observed[key]
        if key == 'algorithm' and self.status_hook is not None:
            self.status_hook(observed)

    def on_odom(self, msg):
        self.raw['odom'] = msg
        if self.odom_copy is not None:
            self.odom_copy(msg)  # fixed shadow-context publisher, never a live-domain endpoint
        q, p, v = msg.pose.pose.orientation, msg.pose.pose.position, msg.twist.twist.linear
        norm = q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w
        now = time.monotonic()
        with self.lock:
            if not math.isfinite(norm) or abs(norm-1.) > .01:
                self.ego = None
                return
            yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec/1e9
            self.ego = Ego(p.x, p.y, p.z, yaw, math.hypot(v.x, v.y), now,
                           msg.header.frame_id, time.time()-stamp)

    def rebuild_world(self):
        self.version += 1
        if self.world:
            self.world.version = self.version  # invalidate every in-progress scenario
        if self.graph and self.route_msg and self.projector:
            ids = [s.preferred_primitive.id for s in self.route_msg.segments]
            self.world = World(self.graph, ids, self.projector)
            self.world.alternatives = [[p.id for p in s.primitives] for s in self.route_msg.segments]
            self.world.version = self.version
        else:
            self.world = None

    def on_route(self, msg):
        with self.lock:
            self.raw['route'] = msg
            if self.route_msg is not None and msg == self.route_msg:
                return
            self.route_msg = msg if msg.header.frame_id == 'map' else None
            self.rebuild_world()

    def on_projector(self, msg):
        with self.lock:
            self.raw['projector'] = msg
            try:
                candidate = TmercProjection.from_msg(msg)
                if self.projector and candidate.describe() == self.projector.describe():
                    return
                self.projector, self.error = candidate, ''
            except Exception as exc:
                self.projector, self.error = None, str(exc)
            self.rebuild_world()

    def on_map(self, msg):
        with self.lock:
            self.raw['map'] = msg
            if self.map_msg is not None and msg == self.map_msg:
                return
            self.map_msg = msg
            self.graph = None
            try:
                if msg.header.frame_id != 'map':
                    raise ValueError('Vector map must use map frame')
                import lanelet2
                from autoware_lanelet2_extension_python.utility import utilities
                from cuip_v2x_emergency_yield.route_geometry import from_lanelet2
                llmap = utilities.fromBinMsg(msg)
                rules = lanelet2.traffic_rules.create(lanelet2.traffic_rules.Locations.Germany,
                                                      lanelet2.traffic_rules.Participants.Vehicle)
                graph = lanelet2.routing.RoutingGraph(llmap, rules)
                self.graph = from_lanelet2(llmap, graph)
                self.error = ''
            except Exception as exc:
                self.error = f'Live map conversion failed: {exc}'
            self.rebuild_world()

    def snapshot(self):
        with self.lock:
            return self.ego, self.world, dict(self.observed), dict(self.receipts), self.error


class Backend(Node):
    def __init__(self, context, ingress, log_root=None, configuration=None, require_evaluator=True, mode='shadow', fault_profile='none', simulator_station_id=None, vehicle_shadow=None,
                 stop_bridge_bench=None):
        # Refuse disabled/tampered profiles before Node creates any ROS endpoints.
        self.profile = OperatingProfile(mode)
        self.profile.require_enabled()
        self.configuration = configuration or AlgorithmConfiguration()
        if simulator_station_id is not None:
            from .simulator_delivery import validate_domains, station_id
            validate_domains(ingress.context.get_domain_id(), context.get_domain_id())
            station_id(simulator_station_id)
            if simulator_station_id not in self.configuration.p['monitored_station_ids']:
                raise ValueError('Simulator configuration must explicitly allow the bound station ID')
            if mode != 'simulation-validation' or fault_profile != 'none':
                raise ValueError('Simulator delivery requires simulation-validation and fault_profile=none')
        if vehicle_shadow is not None:
            # (station, vehicle_domain): physical-vehicle SHADOW only (vehicle_shadow.py).
            if simulator_station_id is not None:
                raise ValueError('Simulator and vehicle shadow delivery are mutually exclusive')
            from .vehicle_shadow_delivery import validate_environment
            from . import vehicle_shadow as VS
            validate_environment(vehicle_shadow[1], ingress.context.get_domain_id(), context.get_domain_id())
            VS.station_id(vehicle_shadow[0])
            VS.verify_test_input(self.configuration.path)
            if mode != 'shadow' or fault_profile != 'none':
                raise ValueError('Vehicle shadow delivery requires the shadow profile and fault_profile=none')
        if stop_bridge_bench is not None:
            # (station, vehicle_domain): BENCH ONLY stop-bridge bench (stop_bridge_bench_delivery.py).
            if simulator_station_id is not None or vehicle_shadow is not None:
                raise ValueError('The stop-bridge bench delivery excludes every other delivery')
            from .stop_bridge_bench_delivery import validate_environment as bench_environment
            from .simulator_delivery import station_id as reserved_station
            bench_environment(stop_bridge_bench[1], ingress.context.get_domain_id(), context.get_domain_id())
            reserved_station(stop_bridge_bench[0])
            if mode != 'simulation-validation' or fault_profile != 'none':
                raise ValueError('The stop-bridge bench delivery requires simulation-validation and fault_profile=none')
        super().__init__('vehicle_test_backend', context=context, enable_rosout=False,
                         start_parameter_services=False, use_global_arguments=False)
        self.ingress = ingress
        self.require_evaluator = require_evaluator
        self.evaluation, self.evaluation_receipt = {}, -math.inf
        self.session, self.started_utc = None, None
        self.context_version = None
        self.last_copies = {}
        self.lock = threading.RLock()
        self.cb = ReentrantCallbackGroup()
        self.engine = Engine(self.publish_sample, self.clear_markers, log_root=log_root)
        self.srm = self.create_publisher(String, self.profile.srm, ShadowDelivery.qos())
        self.bsm = self.create_publisher(String, self.profile.bsm, ShadowDelivery.qos())
        self.delivery = self.profile.create_delivery(
            {'srm': lambda text: self.srm.publish(String(data=text)),
             'bsm': lambda text: self.bsm.publish(String(data=text))}, fault_profile)
        self.create_timer(.01, self.flush_delivery, callback_group=self.cb)
        self.markers = self.create_publisher(MarkerArray, P.MARKERS, LATCHED)
        self.map_markers = self.create_publisher(MarkerArray, P.MAP_MARKERS, LATCHED)
        self.context_markers = self.create_publisher(MarkerArray, P.CONTEXT_MARKERS, LATCHED)
        self.copies = {k: self.create_publisher(t, P.SHADOW_LIVE[k], BEST_EFFORT if k == 'odom' else LATCHED)
                       for k, t in [('odom', Odometry), ('map', LaneletMapBin), ('route', LaneletRoute), ('projector', MapProjectorInfo)]}
        self.ingress.odom_copy = self.copies['odom'].publish
        self.create_subscription(String, P.EVALUATION, self.on_evaluation, LATCHED, callback_group=self.cb)
        self.status_pub = self.create_publisher(String, P.STATUS, LATCHED)
        self.create_subscription(String, P.LEASE, self.on_lease, 10, callback_group=self.cb)
        self.create_service(Trigger, P.CLEAR, self.on_clear, callback_group=self.cb)
        self.server = ActionServer(self, SimulateEmergencyApproach, P.ACTION,
            goal_callback=self.goal, cancel_callback=lambda _: CancelResponse.ACCEPT,
            execute_callback=self.execute, callback_group=self.cb)
        self.create_timer(.2, self.status, callback_group=self.cb)
        self.graph_ok_time = -math.inf
        self.shutting_down = False
        self.prepared = None
        self.shadow_algorithm = None
        self.simulator_delivery = None
        if simulator_station_id is not None:
            from .simulator_delivery import SimulatorDelivery
            self.simulator_delivery = SimulatorDelivery(self, ingress.context, simulator_station_id)
        self.vehicle_shadow_delivery = None
        if vehicle_shadow is not None:
            from .vehicle_shadow_delivery import VehicleShadowDelivery
            self.vehicle_shadow_delivery = VehicleShadowDelivery(self, ingress.context, *vehicle_shadow)
        self.stop_bridge_bench_delivery = None
        if stop_bridge_bench is not None:
            from .stop_bridge_bench_delivery import BenchDelivery
            self.stop_bridge_bench_delivery = BenchDelivery(self, ingress.context, *stop_bridge_bench)

    @property
    def observation_delivery(self):
        """The single configured target delivery (simulator, vehicle shadow or stop-bridge bench), else None."""
        return (getattr(self, 'simulator_delivery', None) or getattr(self, 'vehicle_shadow_delivery', None)
                or getattr(self, 'stop_bridge_bench_delivery', None))

    def create_publisher(self, kind, topic, *args, **kwargs):
        if topic not in ('/parameter_events', P.SRM, P.BSM, P.SIM_SRM, P.SIM_BSM, P.MARKERS, P.STATUS, P.CONTEXT_MARKERS, P.MAP_MARKERS, *P.SHADOW_LIVE.values()):
            raise PermissionError('Shadow backend publisher is outside fixed allowlist')
        return super().create_publisher(kind, topic, *args, **kwargs)

    def create_client(self, *_args, **_kwargs):
        raise PermissionError('Vehicle backend has no service clients, resume or stop-release path')

    def create_service(self, kind, name, *args, **kwargs):
        if name != P.CLEAR:
            raise PermissionError('Only test visualization clearing is allowed')
        return super().create_service(kind, name, *args, **kwargs)

    def verify_isolation(self):
        error = P.graph_error([n for n, _ in self.get_node_names_and_namespaces()],
                              [n for n, _ in self.get_topic_names_and_types()])
        # RViz's generated TF listener is allowed only as a reader, never as a bridge.
        for topic, _ in self.get_topic_names_and_types():
            for info in self.get_publishers_info_by_topic(topic):
                if info.node_name.startswith('transform_listener_impl_') and topic != '/parameter_events':
                    error = 'RViz TF helper unexpectedly publishes data'
        # Verify the actual live node endpoint inventory, not just intended topic strings.
        if list(self.ingress.publishers) or list(self.ingress.clients) or list(self.ingress.services):
            error = 'Live ingress unexpectedly has an outbound endpoint'
        if self.context.get_domain_id() == self.ingress.context.get_domain_id():
            error = 'Live/shadow contexts share a DDS domain'
        if self.observation_delivery:
            error = error or self.observation_delivery.check()
        self.engine.isolation_error = error
        self.graph_ok_time = time.monotonic()
        return error

    def on_lease(self, msg):
        try:
            station = int(msg.data)
            if not 4026531840 <= station <= 4294967295:
                return
        except ValueError:
            return
        with self.lock:
            self.engine.lease(station, time.monotonic())

    def config(self, g):
        if g.path_lanelets and not g.path_lanelets.isdecimal():
            raise ValueError('Select one target lanelet ID')
        # Interface fields irrelevant to this dedicated server are not executable commands.
        for name in ('cancel_after_s', 'srm_cancel_after_s', 'stop_at_s', 'stop_duration_s',
                     'latency_mean_s', 'latency_jitter_s', 'drop_rate', 'clock_skew_s',
                     'bsm_id_rotation_s', 'bsm_drop_start_s', 'bsm_drop_duration_s',
                     'srm_position_offset_m', 'srm_position_drift_mps', 'srm_offset_start_s',
                     'srm_offset_end_s', 'srm_offset_max_m', 'bsm_speed_bias_mps', 'bsm_heading_bias_deg',
                     'restart_after_s', 'restart_on_distance', 'restart_within_m', 'restart_accel_mps2',
                     'second_vehicle', 'conflict_eta_s', 'bsm_position_noise_m'):
            if getattr(g, name):
                raise ValueError(f'{name} is not supported by the shadow vehicle server')
        return Config(scenario=g.scenario, gap_m=g.initial_gap_m, speed_mps=g.ambulance_speed_mps,
            lateral_m=g.lateral_offset_m, rate_hz=g.publish_rate_hz, duration_s=g.max_duration_s,
            pass_m=g.pass_distance_m, accuracy_m=g.bsm_accuracy_m, response_type=g.response_type,
            siren=not g.siren_off, output_format=g.output_format, target_lanelet=g.path_lanelets,
            station_id=g.requestor_id, operating_mode=self.profile.mode)

    def goal(self, request):
        with self.lock:
            if self.engine.state in ACTIVE:
                return GoalResponse.REJECT
            try:
                self.verify_isolation()
                ego, world, _, _, _ = self.ingress.snapshot()
                config = self.config(request)
                if self.observation_delivery and config.station_id != self.observation_delivery.station:
                    raise ValueError('Scenario station ID differs from the delivery station binding')
                if not self.configuration.permits(config.station_id):
                    raise ValueError('Production monitored_station_ids excludes the reserved test station; explicit allow_test_stations is required')
                if self.require_evaluator and (time.monotonic()-self.evaluation_receipt > 1. or not self.evaluation.get('ready')
                        or self.evaluation.get('configuration', {}) != self.configuration.report()
                        or self.evaluation.get('mode') != self.profile.mode):
                    raise ValueError('Independent ROS evaluator unavailable, not ready, or configuration differs')
                self.prepared = self.engine.prepare(config, world, ego, time.monotonic())
                import uuid
                self.session, self.started_utc = uuid.uuid4().hex, time.time()
                if self.engine.recorder:
                    self.engine.recorder.write(dict(event='deployment_context', session=self.session,
                        configuration=self.configuration.report(), profile=self.profile.document,
                        fault_profile=self.delivery.fault, live_domain=self.ingress.context.get_domain_id(),
                        shadow_domain=self.context.get_domain_id()))
                self.engine.evaluate = self.evaluate_shadow
                self.status()
                return GoalResponse.ACCEPT
            except Exception as exc:
                self.engine.finish(str(exc), error=True)
                self.engine.transition('ERROR', str(exc))
                return GoalResponse.REJECT

    def execute(self, handle):
        try:
            while self.context.ok() and not self.shutting_down:
                with self.lock:
                    if handle.is_cancel_requested:
                        self.engine.finish('Operator canceled synthetic observations', canceled=True)
                    ego, world, observed, receipts, error = self.ingress.snapshot()
                    if world is None or world is not self.engine.world:
                        self.engine.finish('Required map/route/projector is no longer available', error=True)
                    if time.monotonic()-self.graph_ok_time > .5:
                        self.verify_isolation()
                    if self.require_evaluator and self.evaluation.get('session') != self.session:
                        if time.monotonic()-self.engine.t0 > 2.:
                            self.engine.finish('Evaluator session acknowledgement timed out', error=True)
                        sample = None
                    else:
                        sample = self.engine.tick(ego, time.monotonic(), time.time())
                    if self.engine.state not in ACTIVE:
                        break
                    if sample:
                        f = SimulateEmergencyApproach.Feedback()
                        f.gap_m, f.distance_m = -sample['relative_longitudinal_m'], sample['distance_m']
                        f.ambulance_speed_mps, f.ego_speed_mps = sample['speed_mps'], ego.speed
                        f.time_to_reach_s = sample['relative_catchup_time_s'] if sample['relative_catchup_time_s'] is not None else -1.
                        f.ambulance_x, f.ambulance_y = sample['x'], sample['y']
                        f.ambulance_heading_deg = sample['heading_deg']
                        f.ambulance_lat, f.ambulance_lon = world.projector.inverse(sample['x'], sample['y'])
                        f.srm_count = self.engine.count if sample['srm_publishing'] else 0
                        handle.publish_feedback(f)
                time.sleep(.01)
            with self.lock:
                self.engine.finish('Backend disconnected', error=True)
                result = SimulateEmergencyApproach.Result()
                result.success = self.engine.state == 'COMPLETED'
                result.message = self.engine.reason
                result.elapsed_s = time.monotonic()-self.engine.t0
                result.srm_count = self.engine.count if self.engine.config.output_format in ('srm', 'both') else 0
                if handle.is_cancel_requested:
                    handle.canceled()
                elif result.success:
                    handle.succeed()
                else:
                    handle.abort()
                return result
        except Exception as exc:
            with self.lock:
                self.engine.finish(f'Action execution failed: {exc}', error=True)
            if handle.is_active:
                handle.abort()
            return SimulateEmergencyApproach.Result(success=False, message=str(exc))

    def on_evaluation(self, msg):
        with self.lock:
            self.evaluation = json.loads(msg.data)
            self.evaluation_receipt = time.monotonic()

    def evaluate_shadow(self, _messages, _world, _ego, mono, _utc):
        # No generator messages enter an evaluator here. Only ROS-delivered status.
        if self.require_evaluator and (mono-self.evaluation_receipt > 1. or not self.evaluation.get('ready')
                or self.evaluation.get('mode') != self.profile.mode
                or self.evaluation.get('configuration') != self.configuration.report()):
            raise ValueError('Independent ROS evaluator disconnected, not ready, or profile/configuration differs')
        result = dict(self.evaluation.get('algorithm') or {}) if self.evaluation.get('session') == self.session else {}
        result['message_path'] = 'independent ROS node; subscriptions only'
        result['evaluation_age_s'] = mono-self.evaluation_receipt
        delivery = getattr(self, 'vehicle_shadow_delivery', None)
        if delivery is not None:
            delivery.record.poll(self.engine.state, self.engine.log_directory, self.engine.t0, mono,
                                 **self.record_ids())
            delivery.record.evaluator(result, mono)
        return result

    def record_ids(self):
        config = self.engine.config
        return dict(session=self.session, scenario=getattr(config, 'scenario', None),
                    station_id=getattr(config, 'station_id', None))

    def publish_context(self, ego, world):
        try:
            if ego:
                ego.validate(time.monotonic())
        except ValueError:
            ego = None
        from .visualization import context_markers, map_markers
        with self.ingress.lock:
            for key, msg in self.ingress.raw.items():
                if key != 'odom' and self.last_copies.get(key) is not msg:
                    self.copies[key].publish(msg)
                    self.last_copies[key] = msg
        version = (id(world), world.version) if world else None
        if version != self.context_version:
            self.map_markers.publish(map_markers(world, self.get_clock().now().to_msg(), ego.z if ego else 0.))
            self.context_version = version
        self.context_markers.publish(context_markers(world, ego, self.get_clock().now().to_msg()))

    def clear_markers(self):
        self.delivery.clear()
        self.shadow_algorithm = None  # discard this scenario's pure test tracks; production holds are untouched
        self.markers.publish(MarkerArray(markers=[Marker(action=Marker.DELETEALL)]))

    def on_clear(self, _request, response):
        with self.lock:
            if self.engine.state in ACTIVE:
                response.success, response.message = False, 'Cancel the scenario before clearing its visualization'
            else:
                self.clear_markers()
                response.success, response.message = True, 'Only test visualization was cleared'
        return response

    def flush_delivery(self):
        with self.lock:
            if self.engine.state in ACTIVE:
                self.delivery.flush(time.monotonic())
            else:
                self.delivery.clear()

    def publish_sample(self, messages, sample):
        # Fixed publishers in the isolated context; never forward to the live context.
        self.delivery.send(messages, sample, time.monotonic())
        array = MarkerArray()
        vehicle = Marker()
        vehicle.header.frame_id = 'map'
        vehicle.header.stamp = self.get_clock().now().to_msg()
        vehicle.ns, vehicle.id, vehicle.type = 'SYNTHETIC_V2X_TEST', 1, Marker.CUBE
        vehicle.pose.position.x, vehicle.pose.position.y, vehicle.pose.position.z = sample['x'], sample['y'], sample['z']+1.
        vehicle.pose.orientation.z, vehicle.pose.orientation.w = math.sin(sample['yaw']/2), math.cos(sample['yaw']/2)
        vehicle.scale.x, vehicle.scale.y, vehicle.scale.z = 7., 2.4, 2.
        vehicle.color.r, vehicle.color.b, vehicle.color.a = 1., 1., .7
        vehicle.lifetime.sec = 1
        array.markers.append(vehicle)
        text = Marker()
        text.header = vehicle.header
        text.ns, text.id, text.type = 'SYNTHETIC_V2X_TEST', 2, Marker.TEXT_VIEW_FACING
        text.pose.position.x, text.pose.position.y, text.pose.position.z = sample['x'], sample['y'], sample['z']+3.
        text.pose.orientation.w = 1.
        text.scale.z = 1.5
        text.color.r, text.color.g, text.color.a = 1., 1., 1.
        text.text = f"SYNTHETIC {sample['station_id']} {self.engine.config.scenario}\n{sample['speed_mps']:.1f} m/s; {sample['distance_m']:.1f} m"
        text.lifetime.sec = 1
        array.markers.append(text)
        path = Marker()
        path.header = vehicle.header
        path.ns, path.id, path.type = 'SYNTHETIC_V2X_TEST', 3, Marker.LINE_STRIP
        path.pose.orientation.w = 1.
        path.scale.x = .3
        path.color.r, path.color.b, path.color.a = 1., 1., .8
        path.lifetime.sec = 1
        # Bounded and downsampled; the model never extrapolates past this trajectory.
        stride = max(1, len(self.engine.path.pts)//300)
        for station in self.engine.path.s[::stride]:
            x, y, _ = self.engine.path.offset(station, self.engine.config.lateral_m)
            path.points.append(Point(x=x, y=y, z=sample['z']))
        array.markers.append(path)
        if sample['conflict']:
            marker = Marker()
            marker.header = vehicle.header
            marker.ns, marker.id, marker.type = 'SYNTHETIC_V2X_TEST', 4, Marker.SPHERE
            marker.pose.position.x, marker.pose.position.y = sample['conflict']['x'], sample['conflict']['y']
            marker.pose.orientation.w = 1.
            marker.scale.x = marker.scale.y = marker.scale.z = 2.
            marker.color.r, marker.color.g, marker.color.a = 1., .5, .8
            marker.lifetime.sec = 1
            array.markers.append(marker)
        self.markers.publish(array)

    def status(self):
        with self.lock:
            if getattr(self, 'vehicle_shadow_delivery', None) is not None:
                self.vehicle_shadow_delivery.record.poll(self.engine.state, self.engine.log_directory,
                                                         getattr(self.engine, 't0', None), **self.record_ids())
            self.verify_isolation()
            ego, world, observed, receipts, error = self.ingress.snapshot()
            self.publish_context(ego, world)
            now = time.monotonic()
            fresh = ego is not None
            try:
                if ego:
                    ego.validate(now)
            except ValueError:
                fresh = False
            lanes = world.graph.matching_lanes(ego.x, ego.y, ego.yaw) if world and ego and fresh else []
            current_lanelet = lanes[0][1] if lanes else None
            state = dict(session=self.session, started_utc=self.started_utc,
                simulator_delivery=self.simulator_delivery.report() if self.simulator_delivery else None,
                vehicle_shadow_delivery=self.vehicle_shadow_delivery.report() if self.vehicle_shadow_delivery else None,
                stop_bridge_bench_delivery=(self.stop_bridge_bench_delivery.report()
                                            if self.stop_bridge_bench_delivery else None),
                bench_only=self.stop_bridge_bench_delivery is not None,
                evaluator=self.evaluation, evaluator_age_s=now-self.evaluation_receipt,
                configuration=self.configuration.report(),
                current_lanelet_id=current_lanelet, state=self.engine.state, reason=self.engine.reason, mode=self.profile.mode,
                deployment_profile=self.profile.document, transport_fault=self.delivery.fault, transport_counts=self.delivery.counts,
                isolation_verified=not self.engine.isolation_error, isolation_error=self.engine.isolation_error,
                live_domain=self.ingress.context.get_domain_id(), shadow_domain=self.context.get_domain_id(),
                localization_fresh=fresh, ego=asdict(ego) if ego else None,
                active_route=bool(world and world.route_ids), map_available=self.ingress.graph is not None,
                generator_available=True, live_error=error, live_monitor=observed,
                live_monitor_age_s={k: now-t for k, t in receipts.items()},
                emergency_yield_available=now-receipts.get('heartbeat', -math.inf) < 2,
                active_test_tracks=(self.engine.latest.get('algorithm', {}).get('tracks', [])
                                    if self.engine.state in ACTIVE else []),
                scenario_config=asdict(self.engine.config) if self.engine.config else None,
                prepared=self.prepared, sample=self.engine.latest,
                shadow_heartbeat=dict(mode=self.engine.state.lower(), age_s=0.),
                shoulder_presets_enabled=False,
                shoulder_blocker='Fresh occupancy, vehicle/planner limits and verified shoulder screening are not connected',
                log_directory=self.engine.log_directory,
                history=self.engine.history)
            # Nulls for unavailable measurements; strict JSON avoids NaN/Infinity in UI/logs.
            self.status_pub.publish(String(data=json.dumps(diagnostic_json(state), allow_nan=False)))


def arguments(argv=None):
    parser = argparse.ArgumentParser(description='Shadow-only vehicle test backend; no ROS remapping accepted')
    parser.add_argument('--live-domain', type=int, default=0)
    parser.add_argument('--shadow-domain', type=int, default=191)
    parser.add_argument('--mode', default='shadow')
    parser.add_argument('--fault-profile', default='none', choices=FAULTS)
    parser.add_argument('--log-root', default=None)
    parser.add_argument('--params-file')
    parser.add_argument('--config-node', default='/emergency_yield')
    parser.add_argument('--allow-test-stations', action='store_true')
    parser.add_argument('--simulator-delivery', action='store_true')
    parser.add_argument('--station-id', type=lambda value: int(value, 0))
    parser.add_argument('--vehicle-shadow-delivery', action='store_true',
                        help='physical-vehicle SHADOW test: --live-domain is the localhost REPLICA domain')
    parser.add_argument('--vehicle-domain', type=int, default=None)
    parser.add_argument('--stop-bridge-bench-delivery', action='store_true',
                        help='BENCH ONLY stop-bridge bench: --live-domain is the bench REPLICA domain, '
                             '--vehicle-domain the emulated bench vehicle domain')
    result = parser.parse_args(argv)
    OperatingProfile(result.mode).require_enabled()
    P.domains(result.live_domain, result.shadow_domain, result.mode)
    if result.vehicle_shadow_delivery:
        from . import vehicle_shadow as VS
        if result.simulator_delivery:
            raise ValueError('Simulator and vehicle shadow delivery are mutually exclusive')
        if result.mode != 'shadow' or result.fault_profile != 'none':
            raise ValueError('Vehicle shadow delivery requires --mode shadow and fault_profile=none')
        if result.vehicle_domain is None or not result.params_file:
            raise ValueError('Vehicle shadow delivery requires --vehicle-domain and the test --params-file')
        VS.domains(result.vehicle_domain, result.live_domain, result.shadow_domain)
        VS.station_id(result.station_id)
        return result
    if result.stop_bridge_bench_delivery:
        from .bench_stack import domains_error
        from .simulator_delivery import station_id
        if result.simulator_delivery:
            raise ValueError('Simulator and stop-bridge bench delivery are mutually exclusive')
        if result.mode != 'simulation-validation' or result.fault_profile != 'none':
            raise ValueError('Stop-bridge bench delivery requires --mode simulation-validation and fault_profile=none')
        if result.vehicle_domain is None or not result.params_file:
            raise ValueError('Stop-bridge bench delivery requires --vehicle-domain and the bench --params-file')
        error = domains_error(result.vehicle_domain, result.live_domain, result.shadow_domain)
        if error:
            raise ValueError(error)
        station_id(result.station_id)
        return result
    if result.vehicle_domain is not None:
        raise ValueError('--vehicle-domain requires --vehicle-shadow-delivery')
    if result.simulator_delivery:
        from .simulator_delivery import station_id
        station_id(result.station_id)
        if result.mode != 'simulation-validation' or result.fault_profile != 'none':
            raise ValueError('Simulator delivery requires simulation-validation and fault_profile=none')
        if min(result.live_domain, result.shadow_domain) < 128:
            raise ValueError('Simulator delivery requires reserved test domains in [128,232]')
    elif result.station_id is not None:
        raise ValueError('--station-id on backend requires --simulator-delivery')
    return result


def main(argv=None):
    options = arguments(argv)
    # Loopback transport is mandatory for both contexts on the Autoware host.
    os.environ['ROS_LOCALHOST_ONLY'] = '1'
    os.environ.pop('CYCLONEDDS_URI', None)
    live, shadow = Context(), Context()
    live.init(args=[], domain_id=options.live_domain)
    shadow.init(args=[], domain_id=options.shadow_domain)
    ingress = backend = None
    ex_live = MultiThreadedExecutor(num_threads=2, context=live)
    ex_shadow = MultiThreadedExecutor(num_threads=4, context=shadow)
    threads = []
    stopped = threading.Event()
    def stop(_sig, _frame):
        stopped.set()
    old = {sig: signal.signal(sig, stop) for sig in (signal.SIGINT, signal.SIGTERM)}
    try:
        ingress = Ingress(live)
        backend = Backend(shadow, ingress, options.log_root,
                          AlgorithmConfiguration(options.params_file, options.config_node, options.allow_test_stations),
                          mode=options.mode, fault_profile=options.fault_profile,
                          simulator_station_id=options.station_id if options.simulator_delivery else None,
                          vehicle_shadow=(options.station_id, options.vehicle_domain)
                          if options.vehicle_shadow_delivery else None,
                          stop_bridge_bench=(options.station_id, options.vehicle_domain)
                          if options.stop_bridge_bench_delivery else None)
        ex_live.add_node(ingress)
        if backend.observation_delivery:
            ex_live.add_node(backend.observation_delivery.sink)
        ex_shadow.add_node(backend)
        for executor in (ex_live, ex_shadow):
            thread = threading.Thread(target=executor.spin, daemon=True)
            thread.start()
            threads.append(thread)
        while not stopped.wait(.1):
            if any(not thread.is_alive() for thread in threads):
                raise RuntimeError('ROS executor disconnected')
    finally:
        if backend:
            with backend.lock:
                backend.shutting_down = True
                backend.engine.finish('Backend shutdown', canceled=True)
        for executor in (ex_shadow, ex_live):
            executor.shutdown(timeout_sec=3.)
        if backend and backend.vehicle_shadow_delivery:
            backend.vehicle_shadow_delivery.record.close()
        for node in (backend, ingress):
            if node:
                node.destroy_node()
        if backend and backend.observation_delivery:
            backend.observation_delivery.sink.destroy_node()
        for context in (shadow, live):
            if context.ok():
                context.shutdown()
        for sig, handler in old.items():
            signal.signal(sig, handler)
