"""Action server: simulates an ambulance approaching the ego AV from behind,
overtaking it and driving away, publishing fake SRMs and/or BSMs (output_format
srm | bsm | both, default srm) based on the live ego pose. Every scenario works for
every format; BSMs carry the same station id (TemporaryID) as the SRMs.

Action: /simulate_emergency_approach  (fake_srm_interfaces/action/SimulateEmergencyApproach)

Positions are converted map XY -> lat/lon only with the projector received on
/map/map_projector_info (TransverseMercator/WGS84). Until a valid projector is
received every goal is rejected and nothing is published.
"""
import math
import random
import threading
import time

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from autoware_map_msgs.msg import MapProjectorInfo
from nav_msgs.msg import Odometry
from visualization_msgs.msg import Marker

from fake_srm_interfaces.action import SimulateEmergencyApproach
from fake_srm_generator import bsm_builder, perturbations, srm_builder
from fake_srm_generator.goal_check import check_goal
from fake_srm_generator.projection import TmercProjection
from fake_srm_generator.trajectory import (
    Breadcrumb, RateLock, ambulance_pose, enu_yaw_to_j2735_heading_deg)
from fake_srm_generator.lanelet_path import (PolylinePath, build_centerline, first_conflict,
                                             sequence_centerline)
from fake_srm_generator.scenario import Motion, Network
from fake_srm_generator.schedule import cancel_srm_stream

PATH_SOURCES = ('breadcrumb', 'lanelet')
OUTPUT_FORMATS = ('srm', 'bsm', 'both')


def _yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class FakeSrmActionServer(Node):
    def __init__(self):
        super().__init__('fake_srm_action_server')

        p = self.declare_parameter
        self.odom_topic = p('odom_topic', '/localization/kinematic_state').value
        self.srm_topic = p('srm_topic', '/v2x/srm').value
        self.projector_topic = p('projector_topic', '/map/map_projector_info').value
        self.marker_topic = p('marker_topic', '/fake_srm/ambulance_marker').value
        self.map_frame = p('map_frame', 'map').value
        # Optional cross-check only; NaN disables it. The conversion always uses the
        # projector received at runtime.
        self.check_lat = p('map_origin_lat', float('nan')).value
        self.check_lon = p('map_origin_lon', float('nan')).value
        self.station_id = p('station_id', 19).value
        self.lane = p('lane', 1).value
        self.signal_group = p('signal_group', 1).value
        self.intersection = p('intersection', 'fake_srm_test').value
        self.vehicle_type = p('vehicle_type', 'emergency').value
        self.request_type = p('request_type', 'preemptionRequest').value
        self.odom_timeout_s = p('odom_timeout_s', 0.5).value
        self.breadcrumb_step_m = p('breadcrumb_step_m', 0.3).value
        # Copies of the yield node's release settings (not read from it at runtime).
        self.release_distance_m = p('yield_release_distance_m', 150.0).value
        self.release_confirmation_s = p('yield_release_confirmation_s', 2.0).value
        self.release_margin_m = p('release_margin_m', 20.0).value
        # breadcrumb: behind the ego the ambulance follows the path the ego drove.
        # lanelet: it drives on the centerline of the ego's ORIGINAL route lanelets
        # (route captured at goal start + vector map), so a pulled-over ego is
        # passed beside, not driven through.
        self.path_source = p('ambulance_path_source', 'breadcrumb').value
        if self.path_source not in PATH_SOURCES:
            raise ValueError(f'ambulance_path_source must be one of {PATH_SOURCES}')
        self.route_topic = p('route_topic', '/planning/mission_planning/route').value
        self.vector_map_topic = p('vector_map_topic', '/map/vector_map').value
        # Output: srm (legacy) | bsm | both; a goal may override it (output_format).
        self.output_format = p('output_format', 'srm').value
        if self.output_format not in OUTPUT_FORMATS:
            raise ValueError(f'output_format must be one of {OUTPUT_FORMATS}')
        self.bsm_topic = p('bsm_topic', '/v2x/bsm').value
        self.bsm_rate_hz = float(p('bsm_rate_hz', 10.0).value)
        if not 1.0 <= self.bsm_rate_hz <= 50.0:
            raise ValueError('bsm_rate_hz must be in [1, 50]')
        self.lightbar_active = bool(p('lightbar_active', True).value)
        self.siren_active = bool(p('siren_active', True).value)
        self.response_type = p('response_type', 'emergency').value
        # true: every SRM carries the optional J2735 fields (timeStamp/second/sequenceNumber,
        # requestor position/heading/speed), as the goal flags include_timestamps +
        # include_heading_speed do per goal.
        self.srm_optional_fields = bool(p('srm_optional_fields', False).value)
        bsm_builder.validate_fields(station_id=self.station_id, response_type=self.response_type)

        # Fail loudly at startup on static fields the yield node would reject.
        srm_builder.validate_fields(
            station_id=self.station_id, lane=self.lane, signal_group=self.signal_group,
            intersection=self.intersection, vehicle_type=self.vehicle_type,
            request_type=self.request_type)

        self._cb = ReentrantCallbackGroup()
        self._lock = threading.Lock()
        self._crumb = Breadcrumb(min_step_m=self.breadcrumb_step_m)
        self._ego = None          # (x, y, z, yaw, speed, receipt_monotonic)
        self._goal_active = False
        self._proj = None
        self._proj_error = f'no {self.projector_topic} received yet'
        self._route_ids = None    # latest route's preferred lanelet ids
        self._map_msg = None      # latest LaneletMapBin (converted lazily)
        self._ll_map = None
        self._ll_graph = None
        self._goal_route_ids = None

        self.create_subscription(
            Odometry, self.odom_topic, self._on_odom,
            QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT),
            callback_group=self._cb)
        # Autoware's map_projection_loader publishes this latched.
        self.create_subscription(
            MapProjectorInfo, self.projector_topic, self._on_projector,
            QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                       reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL),
            callback_group=self._cb)
        if self.path_source == 'lanelet':
            from autoware_map_msgs.msg import LaneletMapBin
            from autoware_planning_msgs.msg import LaneletRoute
            latched = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                                 reliability=ReliabilityPolicy.RELIABLE,
                                 durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.create_subscription(LaneletRoute, self.route_topic, self._on_route, latched,
                                     callback_group=self._cb)
            self.create_subscription(LaneletMapBin, self.vector_map_topic, self._on_map, latched,
                                     callback_group=self._cb)
        self._srm_pub = srm_builder.make_publisher(self, self.srm_topic)
        self._bsm_pub = srm_builder.make_publisher(self, self.bsm_topic)
        self._marker_pub = self.create_publisher(Marker, self.marker_topic, 10)

        self._server = ActionServer(
            self, SimulateEmergencyApproach, 'simulate_emergency_approach',
            execute_callback=self._execute,
            goal_callback=self._on_goal,
            cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=self._cb)

        self.get_logger().info(
            f'Ready. odom={self.odom_topic} srm={self.srm_topic} bsm={self.bsm_topic} '
            f'output_format={self.output_format} station_id={self.station_id} '
            f'projector={self.projector_topic} ambulance_path_source={self.path_source}; goals are rejected until a TransverseMercator/WGS84 '
            'projector is received')

    # ------------------------------------------------------------- inputs
    def _on_odom(self, msg: Odometry):
        pos = msg.pose.pose.position
        yaw = _yaw_from_quat(msg.pose.pose.orientation)
        v = math.hypot(msg.twist.twist.linear.x, msg.twist.twist.linear.y)
        with self._lock:
            self._ego = (pos.x, pos.y, pos.z, yaw, v, time.monotonic())
            if self._goal_active and self._crumb.pts:
                self._crumb.update(pos.x, pos.y, yaw)

    def _on_route(self, msg):
        ids = [seg.preferred_primitive.id for seg in msg.segments]
        with self._lock:
            self._route_ids = ids or None

    def _on_map(self, msg):
        with self._lock:
            self._map_msg, self._ll_map, self._ll_graph = msg, None, None
        self.get_logger().info(f'Received {self.vector_map_topic}')

    def _lanelet_lookups(self):
        """(centerline_of, predecessors_of) from the vector map (converted once)."""
        import lanelet2
        from autoware_lanelet2_extension_python.utility import utilities
        if self._ll_map is None:
            # fromBinMsg(msg) -> LaneletMap (lanelet2 must be imported first so
            # the boost converters are registered).
            self._ll_map = utilities.fromBinMsg(self._map_msg)
            rules = lanelet2.traffic_rules.create(lanelet2.traffic_rules.Locations.Germany,
                                                  lanelet2.traffic_rules.Participants.Vehicle)
            self._ll_graph = lanelet2.routing.RoutingGraph(self._ll_map, rules)
        layer, graph = self._ll_map.laneletLayer, self._ll_graph

        def centerline_of(lid):
            return [(p.x, p.y) for p in layer[lid].centerline]

        def predecessors_of(lid):
            return [ll.id for ll in graph.previous(layer[lid])]
        return centerline_of, predecessors_of

    def _on_projector(self, msg: MapProjectorInfo):
        log = self.get_logger()
        log.info(f'Received {self.projector_topic}: projector_type={msg.projector_type!r} '
                 f'vertical_datum={msg.vertical_datum!r} origin=({msg.map_origin.latitude:.10f}, '
                 f'{msg.map_origin.longitude:.10f}, alt {msg.map_origin.altitude:.3f}) '
                 f'scale_factor={float(msg.scale_factor):.9g}')
        try:
            proj = TmercProjection.from_msg(msg)
            mismatch = proj.check_origin(self.check_lat, self.check_lon)
            if mismatch:
                raise ValueError(mismatch)
        except ValueError as exc:
            with self._lock:
                self._proj, self._proj_error = None, str(exc)
            log.error(f'Projector REJECTED, all goals will be rejected: {exc}')
            return
        with self._lock:
            self._proj, self._proj_error = proj, ''
        log.info(f'Projector accepted: {proj.describe()}')

    # --------------------------------------------------------------- goal
    def _on_goal(self, g):
        log = self.get_logger()
        bad = check_goal(g, self.release_distance_m, self.release_margin_m, self.path_source)
        if g.output_format not in ('',) + OUTPUT_FORMATS:
            bad.append(f'output_format in {OUTPUT_FORMATS} or empty')
        bad += bsm_builder.check_perturbation(g.bsm_id_rotation_s, g.bsm_drop_start_s, g.bsm_drop_duration_s)
        bad += perturbations.check_goal(g)
        if bad:
            log.error('Goal rejected, need: ' + ', '.join(bad))
            return GoalResponse.REJECT
        clear_s = (g.pass_distance_m - self.release_distance_m) / g.ambulance_speed_mps
        if clear_s < self.release_confirmation_s + 1.0:
            log.warn(f'With a stationary ego the ambulance spends only {clear_s:.1f} s between '
                     f'{self.release_distance_m:g} m and pass_distance_m; the yield node needs '
                     f'{self.release_confirmation_s:g} s outside the release radius before the '
                     'SRMs stop, or it holds the yield (SRM timeout path).')
        with self._lock:
            if self._proj is None:
                log.error(f'Goal rejected: no valid map projector ({self._proj_error})')
                return GoalResponse.REJECT
            if self._goal_active:
                log.error('Goal rejected: one already running')
                return GoalResponse.REJECT
            if self.path_source == 'lanelet' and (self._route_ids is None or self._map_msg is None):
                log.error(f'Goal rejected: ambulance_path_source=lanelet needs {self.route_topic} '
                          f'and {self.vector_map_topic}')
                return GoalResponse.REJECT
            if self._ego is None or time.monotonic() - self._ego[5] > self.odom_timeout_s:
                log.error('Goal rejected: no fresh odometry')
                return GoalResponse.REJECT
            self._goal_active = True
        return GoalResponse.ACCEPT

    def _execute(self, goal_handle):
        g = goal_handle.request
        result = SimulateEmergencyApproach.Result()
        station_id = g.requestor_id or self.station_id
        station2 = perturbations.second_station_id(station_id, g.second_station_id) if g.second_vehicle else None
        scenario = g.scenario or 'behind'
        with self._lock:
            proj = self._proj
            x, y, _, yaw, ego_v0, _ = self._ego
            self._crumb.reset()
            self._crumb.update(x, y, yaw)
            amb_s = self._crumb.ego_s - g.initial_gap_m
            route_ids = list(self._route_ids) if self._route_ids else None
        path = None        # ambulance path (lanelet source)
        route_path = None  # ego route (gap reference)
        if self.path_source == 'lanelet':
            try:
                with self._lock:
                    centerline_of, predecessors_of = self._lanelet_lookups()
                pts, ids = build_centerline(route_ids, centerline_of, predecessors_of,
                                            g.initial_gap_m + 50.0)
                route_path = PolylinePath(pts)
                ego_path_s = route_path.project(x, y)
                path = route_path
                if scenario in ('ahead', 'oncoming', 'parked'):
                    amb_s = ego_path_s + g.initial_gap_m
                elif scenario == 'path':
                    seq = [int(v) for v in g.path_lanelets.replace(' ', '').split(',') if v]
                    path = PolylinePath(sequence_centerline(seq, centerline_of))
                    hit = first_conflict(path, route_path, ego_path_s)
                    amb_s = 0.
                    if hit is not None and g.conflict_eta_s >= 0:
                        eta = g.conflict_eta_s
                        if eta == 0:
                            eta = (hit[1] - ego_path_s) / max(ego_v0, 0.5)
                        # May be negative: the path extends straight before its start.
                        amb_s = hit[0] - g.ambulance_speed_mps * eta
                    self.get_logger().info(
                        f'Path ambulance: lanelets {seq} ({path.length:.0f} m), conflict with the route '
                        f'{"none" if hit is None else f"at path s={hit[0]:.1f}, route s={hit[1]:.1f}"}; '
                        f'start s={amb_s:.1f}')
                else:
                    amb_s = ego_path_s - g.initial_gap_m
                self.get_logger().info(
                    f'Lanelet ambulance path: lanelets {ids} ({route_path.length:.0f} m), ego at s={ego_path_s:.1f}')
            except Exception as exc:  # map/route unusable: fail the goal, publish nothing
                with self._lock:
                    self._goal_active = False
                goal_handle.abort()
                result.success, result.message = False, f'lanelet ambulance path unavailable: {exc!r}'
                self.get_logger().error(result.message)
                return result

        motion = Motion(scenario, amb_s, g.ambulance_speed_mps, g.stop_at_s, g.stop_duration_s,
                        g.restart_after_s, g.restart_accel_mps2)
        response_type = g.response_type or self.response_type
        siren = self.siren_active and not g.siren_off
        sizes = {station_id: (g.vehicle_width_m, g.vehicle_length_m)}
        if station2 is not None:
            sizes[station2] = (g.second_width_m, g.second_length_m)
        fmt = g.output_format or self.output_format
        send_srm, send_bsm = fmt in ('srm', 'both'), fmt in ('bsm', 'both')
        net = Network(g.latency_mean_s, g.latency_jitter_s, g.drop_rate, g.random_seed)
        bnet = Network(g.latency_mean_s, g.latency_jitter_s, g.drop_rate,
                       g.random_seed + 1 if g.random_seed else 0)
        srm_full = self.srm_optional_fields
        noise_sigma = perturbations.bsm_noise_sigma(g.bsm_accuracy_m, g.bsm_position_noise_m)
        noise_rnd = random.Random(g.random_seed + 2 if g.random_seed else None)
        period = 1.0 / g.publish_rate_hz
        bsm_period = 1.0 / self.bsm_rate_hz
        t0 = time.monotonic()
        last = t0
        next_gen = t0 if send_srm else math.inf
        next_bsm = t0 if send_bsm else math.inf
        seq = 0
        bseq = 0
        published = 0
        late_ticks = 0
        passed = False
        min_abs_gap = float('inf')
        self.get_logger().info(
            f'Start {scenario}: gap={g.initial_gap_m:.1f} m, v_amb={g.ambulance_speed_mps:.1f} m/s, '
            f'pass_distance={g.pass_distance_m:.1f} m, lateral={g.lateral_offset_m:.1f} m, '
            f'rate={g.publish_rate_hz:.1f} Hz, station_id={station_id}, timestamps={g.include_timestamps}, '
            f'heading_speed={g.include_heading_speed}, latency={g.latency_mean_s:g}+-{g.latency_jitter_s:g} s, '
            f'drop={g.drop_rate:g}, skew={g.clock_skew_s:g} s, output_format={fmt}'
            + (f' (bsm {self.bsm_rate_hz:g} Hz, lights={self.lightbar_active}, siren={self.siren_active}, '
               f'responseType={self.response_type}, id_rotation={g.bsm_id_rotation_s:g} s, '
               f'drop={g.bsm_drop_start_s:g}+{g.bsm_drop_duration_s:g} s, speed_bias={g.bsm_speed_bias_mps:g} m/s, '
               f'heading_bias={g.bsm_heading_bias_deg:g} deg, accuracy={g.bsm_accuracy_m:g} m, noise={noise_sigma:g} m)'
               if send_bsm else '')
            + (f', srm_offset={g.srm_position_offset_m:g} m + {g.srm_position_drift_mps:g} m/s '
               f'[{g.srm_offset_start_s:g}, {g.srm_offset_end_s or "end"}] cap {g.srm_offset_max_m:g}'
               if send_srm and (g.srm_position_offset_m or g.srm_position_drift_mps) else '')
            + (f', second vehicle {station2}: {g.second_longitudinal_m:g} m behind, {g.second_lateral_m:g} m left, '
               f'rotate={g.second_rotate_ids} phase={g.second_rotation_phase_s:g} s' if station2 is not None else '')
            + (', srm_optional_fields' if srm_full and send_srm else '')
            + (f', parked: responseType={response_type} siren={siren} size={sizes} restart_after={g.restart_after_s:g} s '
               f'restart_on_distance={g.restart_on_distance} within={g.restart_within_m:g} m' if scenario == 'parked'
               else ''))

        def finish(success, text, state):
            result.success = success
            result.message = text
            result.passed = passed
            result.min_abs_gap_m = min_abs_gap if min_abs_gap != float('inf') else -1.0
            result.srm_count = published
            result.elapsed_s = time.monotonic() - t0
            self._delete_marker()
            with self._lock:
                self._goal_active = False
            getattr(goal_handle, state)()
            self.get_logger().info(f'{state}: {text} (format={fmt}, generated srm={seq} bsm={bseq}, '
                                   f'published={published}, dropped={net.dropped + bnet.dropped}, '
                                   f'passed={passed}, late_ticks={late_ticks})')
            return result

        try:
            while rclpy.ok():
                if goal_handle.is_cancel_requested:
                    return finish(False, 'canceled - stopped publishing', 'canceled')
                now = time.monotonic()
                if g.cancel_after_s > 0 and now-t0 >= g.cancel_after_s:
                    return finish(False, f'simulated V2X source cancellation after {g.cancel_after_s:g} s', 'canceled')
                if cancel_srm_stream(send_srm, g.srm_cancel_after_s, now-t0):
                    send_srm = False
                    next_gen = math.inf
                    self.get_logger().info(f'Simulated SRM cancellation after {g.srm_cancel_after_s:g} s; BSM continues')
                if now - t0 > g.max_duration_s:
                    return finish(True if scenario in ('ahead', 'path', 'parked') else passed,
                                  'max_duration reached', 'succeed')
                due_srm, due_bsm = now >= next_gen, now >= next_bsm
                if due_srm or due_bsm:
                    if due_srm:
                        if now > next_gen + period:      # overrun: no burst
                            late_ticks += 1
                            next_gen = now
                        next_gen += period
                    if due_bsm:
                        if now > next_bsm + bsm_period:
                            late_ticks += 1
                            next_bsm = now
                        next_bsm += bsm_period
                    with self._lock:
                        ego = self._ego
                        stale = now - ego[5] > self.odom_timeout_s
                        if not stale:
                            ego_x, ego_y, ego_z, ego_yaw, ego_v, _ = ego
                            if path is not None and scenario == 'parked' and g.restart_on_distance and \
                                    motion.started is None and \
                                    amb_s - route_path.project(ego_x, ego_y, ego_path_s) <= g.restart_within_m:
                                motion.start()
                                self.get_logger().info(f'Parked vehicle starts moving (ego within '
                                                       f'{g.restart_within_m:g} m)')
                            amb_s, amb_v = motion.step(now - last)
                            if path is not None:
                                ego_path_s = route_path.project(ego_x, ego_y, ego_path_s)
                                ego_s = ego_path_s
                                ax, ay, ayaw = path.offset(amb_s, g.lateral_offset_m)
                                if motion.direction < 0:
                                    ayaw += math.pi
                                ref_s = amb_s if path is route_path else route_path.project(ax, ay)
                                if station2 is not None:
                                    bx, by, byaw = path.offset(amb_s - motion.direction*g.second_longitudinal_m,
                                                               g.lateral_offset_m + g.second_lateral_m)
                                    if motion.direction < 0:
                                        byaw += math.pi
                            else:
                                lx, ly, ls = self._crumb.pts[-1]
                                ego_s = ls + math.hypot(ego_x - lx, ego_y - ly)
                                ax, ay, ayaw = ambulance_pose(
                                    self._crumb, amb_s, ego_x, ego_y, ego_yaw, ego_s,
                                    g.lateral_offset_m)
                                ref_s = amb_s
                                if station2 is not None:
                                    bx, by, byaw = ambulance_pose(
                                        self._crumb, amb_s - g.second_longitudinal_m, ego_x, ego_y, ego_yaw,
                                        ego_s, g.lateral_offset_m + g.second_lateral_m)
                            gap = ego_s - ref_s     # >0 behind, <0 ahead
                    last = now
                    if stale:
                        return finish(False, 'odometry timeout - stopped publishing', 'abort')
                    if scenario in ('behind', 'parallel') and not passed and gap < 0.0:
                        passed = True
                        self.get_logger().info('Ambulance passed the ego vehicle')
                    if scenario == 'parked' and not passed and gap > 0.0:
                        passed = True
                        self.get_logger().info('Ego passed the parked vehicle')
                    if scenario == 'oncoming' and not passed and gap > 0.0:
                        passed = True
                        self.get_logger().info('Oncoming ambulance passed the ego vehicle')
                    min_abs_gap = min(min_abs_gap, abs(gap))
                    elapsed = now - t0
                    soff = perturbations.srm_offset_m(elapsed, g.srm_position_offset_m, g.srm_position_drift_mps,
                                                      g.srm_offset_start_s, g.srm_offset_end_s, g.srm_offset_max_m)
                    vehicles = [(station_id, ax, ay, ayaw, perturbations.rotated_id(
                        station_id, elapsed, g.bsm_id_rotation_s))]
                    if station2 is not None:
                        vehicles.append((station2, bx, by, byaw, perturbations.rotated_id(
                            station2, elapsed, g.bsm_id_rotation_s if g.second_rotate_ids else 0.,
                            g.second_rotation_phase_s)))
                    for vid, vx, vy, vyaw, vbsm_id in vehicles:
                        lat, lon = proj.inverse(vx, vy)
                        heading = enu_yaw_to_j2735_heading_deg(vyaw)
                        if due_srm:
                            timed = g.include_timestamps or srm_full
                            kin = g.include_heading_speed or srm_full
                            slat, slon = proj.inverse(*perturbations.offset_xy(vx, vy, vyaw, soff)) if soff else (lat, lon)
                            srm = srm_builder.build_srm(
                                lat=slat, lon=slon, station_id=vid, lane=self.lane,
                                signal_group=self.signal_group, intersection=self.intersection,
                                vehicle_type=self.vehicle_type, request_type=self.request_type,
                                source_utc=time.time() + g.clock_skew_s if timed else None,
                                msg_count=seq if timed else None,
                                heading_deg=heading if kin else None,
                                speed_mps=amb_v if kin else None, position=kin, elevation_m=ego_z)
                            net.submit(now, srm_builder.to_msg(srm))
                        in_drop = bsm_builder.perturbed_id(vid, elapsed, 0., g.bsm_drop_start_s,
                                                           g.bsm_drop_duration_s) is None
                        if due_bsm and not in_drop:
                            rh, rv = perturbations.biased_kinematics(heading, amb_v, g.bsm_heading_bias_deg,
                                                                     g.bsm_speed_bias_mps)
                            blat, blon = (proj.inverse(*perturbations.noisy_xy(vx, vy, noise_sigma, noise_rnd))
                                          if noise_sigma > 0 else (lat, lon))
                            bsm = bsm_builder.build_bsm(
                                lat=blat, lon=blon, station_id=vbsm_id, source_utc=time.time() + g.clock_skew_s,
                                accuracy_m=perturbations.bsm_accuracy(g.bsm_accuracy_m),
                                msg_count=bseq, heading_deg=rh, speed_mps=rv, elevation_m=ego_z,
                                lightbar_active=self.lightbar_active, siren_active=siren,
                                response_type=response_type,
                                width_m=sizes.get(vid, (0., 0.))[0] or None,
                                length_m=sizes.get(vid, (0., 0.))[1] or None)
                            bnet.submit(now, srm_builder.to_msg(bsm))
                    if due_srm:
                        seq += 1
                    if due_bsm and not in_drop:
                        bseq += 1
                    lat, lon = proj.inverse(ax, ay)
                    heading = enu_yaw_to_j2735_heading_deg(ayaw)
                    self._publish_marker(ax, ay, ego_z, ayaw, g.vehicle_width_m, g.vehicle_length_m)
                    if station2 is not None and scenario == 'parked':
                        self._publish_marker(bx, by, ego_z, byaw, g.second_width_m, g.second_length_m, 1)
                    closing = (g.ambulance_speed_mps - ego_v if scenario != 'oncoming'
                               else g.ambulance_speed_mps + ego_v)
                    fb = SimulateEmergencyApproach.Feedback()
                    fb.gap_m = gap
                    fb.distance_m = math.hypot(ax - ego_x, ay - ego_y)
                    fb.passed = passed
                    fb.ambulance_speed_mps = amb_v
                    fb.ego_speed_mps = ego_v
                    fb.time_to_reach_s = abs(gap) / closing if (closing > 0.1 and (
                        gap > 0) == (scenario != 'oncoming')) else -1.0
                    fb.ambulance_x, fb.ambulance_y = ax, ay
                    fb.ambulance_heading_deg = heading
                    fb.ambulance_lat, fb.ambulance_lon = lat, lon
                    fb.srm_count = seq + bseq
                    goal_handle.publish_feedback(fb)
                    last_gap = gap + (g.second_longitudinal_m if station2 is not None else 0.)
                    if scenario in ('behind', 'parallel') and -max(gap, last_gap) >= g.pass_distance_m:
                        return finish(True, f'ambulance passed and is {g.pass_distance_m:g} m ahead',
                                      'succeed')
                    if scenario == 'oncoming' and min(gap, gap - (g.second_longitudinal_m if station2 is not None
                                                                   else 0.)) >= g.pass_distance_m:
                        return finish(True, f'oncoming ambulance is {g.pass_distance_m:g} m behind',
                                      'succeed')
                    if scenario == 'parked':
                        last_s = gap if station2 is None else min(gap, gap + g.second_longitudinal_m)
                        if last_s >= g.pass_distance_m:
                            return finish(True, f'ego is {g.pass_distance_m:g} m past the scene', 'succeed')
                        if motion.started is not None and amb_s - motion.s0 >= g.pass_distance_m + 100.:
                            return finish(True, f'restarted vehicle drove {g.pass_distance_m + 100.:g} m', 'succeed')
                    if scenario == 'path' and amb_s >= path.length + g.pass_distance_m:
                        # Beyond its last lanelet the path continues straight for pass_distance_m.
                        return finish(True, 'ambulance reached the end of its path', 'succeed')
                for msg in net.due(time.monotonic()):
                    self._srm_pub.publish(msg)
                    published += 1
                for msg in bnet.due(time.monotonic()):
                    self._bsm_pub.publish(msg)
                    published += 1
                wake = min(next_gen, next_bsm, net.next_release(), bnet.next_release()) - time.monotonic()
                if wake > 0:
                    time.sleep(min(wake, period, bsm_period))
        except Exception as e:  # never leave goal_active stuck
            self.get_logger().error(f'execute failed: {e!r}')
            return finish(False, f'exception: {e!r}', 'abort')

        return finish(False, 'shutdown', 'abort')

    # --------------------------------------------------------------- marker
    def _publish_marker(self, x, y, z, yaw, width=0., length=0., marker_id=0):
        m = Marker()
        m.header.frame_id = self.map_frame
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns, m.id = 'fake_ambulance', marker_id
        m.type, m.action = Marker.CUBE, Marker.ADD
        m.pose.position.x, m.pose.position.y, m.pose.position.z = x, y, z + 1.2
        m.pose.orientation.z = math.sin(yaw / 2.0)
        m.pose.orientation.w = math.cos(yaw / 2.0)
        m.scale.x, m.scale.y, m.scale.z = length or 6.5, width or 2.4, 2.6
        m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.1, 0.1, 0.8
        self._marker_pub.publish(m)

    def _delete_marker(self):
        for marker_id in (0, 1):
            m = Marker()
            m.header.frame_id = self.map_frame
            m.ns, m.id, m.action = 'fake_ambulance', marker_id, Marker.DELETE
            self._marker_pub.publish(m)


def main(args=None):
    rclpy.init(args=args)
    node = FakeSrmActionServer()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
