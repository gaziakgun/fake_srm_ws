"""ROS-free validation, map-relative generation and bounded scenario lifecycle."""
from dataclasses import asdict, dataclass
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import uuid

from fake_srm_generator.lanelet_path import PolylinePath, build_centerline, first_conflict
from fake_srm_generator import bsm_builder, srm_builder
from fake_srm_generator.goal_check import RESPONSE_TYPES
from cuip_v2x_emergency_yield.route_geometry import _point_in_polygon
from cuip_v2x_emergency_yield.shoulder_search import overlaps as polygons_overlap

PRESETS = {
    'behind': dict(gap_m=375., speed_mps=15., lateral_m=0.),
    'ahead': dict(gap_m=300., speed_mps=5., lateral_m=0.),
    'stopped_ahead': dict(gap_m=150., speed_mps=0., lateral_m=0.),
    'oncoming': dict(gap_m=300., speed_mps=15., lateral_m=0.),
    'wrong_way': dict(gap_m=300., speed_mps=12., lateral_m=0.),
    'crossing': dict(gap_m=80., speed_mps=10., lateral_m=0.),
    'roadside': dict(gap_m=150., speed_mps=0., lateral_m=-3.2, response_type='stationary', siren=False),
    'obstructing': dict(gap_m=150., speed_mps=0., lateral_m=-2.4, response_type='stationary', siren=False),
    'behind_shoulder': dict(gap_m=750., speed_mps=10., lateral_m=0.),
    'behind_no_shoulder': dict(gap_m=250., speed_mps=15., lateral_m=0.),
}
ACTIVE = {'VALIDATING', 'STARTING', 'RUNNING', 'CANCELLING'}


@dataclass(frozen=True)
class Config:
    scenario: str = 'behind'
    gap_m: float = 375.
    speed_mps: float = 15.
    lateral_m: float = 0.
    rate_hz: float = 10.
    duration_s: float = 120.
    pass_m: float = 200.
    accuracy_m: float = .3
    response_type: str = 'emergency'
    siren: bool = True
    output_format: str = 'both'
    path_source: str = 'lanelet'
    target_lanelet: str = ''
    station_id: int = 4026531841
    operating_mode: str = 'shadow'

    def validate(self):
        if self.operating_mode not in ('shadow', 'simulation-validation'):
            raise ValueError('Only isolated shadow and simulation-validation modes are enabled')
        if self.scenario not in PRESETS:
            raise ValueError('Unknown scenario')
        if self.path_source != 'lanelet':
            raise ValueError('Only bounded live lanelet paths are allowed; no breadcrumb extrapolation')
        for name, lo, hi in [('gap_m', .1, 1500), ('speed_mps', 0, 55), ('lateral_m', -10, 10),
                             ('rate_hz', 1, 50), ('duration_s', .1, 300), ('pass_m', 0, 1000),
                             ('accuracy_m', .05, 12.7)]:
            value = getattr(self, name)
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or not lo <= value <= hi:
                raise ValueError(f'{name} must be finite in [{lo}, {hi}]')
        stationary = self.scenario in ('stopped_ahead', 'roadside', 'obstructing')
        if stationary != (self.speed_mps == 0):
            raise ValueError('Stationary presets require zero speed; moving presets require positive speed')
        if self.scenario in ('oncoming', 'wrong_way', 'crossing') and self.lateral_m != 0:
            raise ValueError('Use the mapped target lane for this scenario; lateral offset must be zero')
        if self.output_format not in ('srm', 'bsm', 'both'):
            raise ValueError('Format must be srm, bsm or both')
        if self.response_type not in RESPONSE_TYPES or type(self.siren) is not bool:
            raise ValueError('Invalid emergency response type or siren status')
        if type(self.station_id) is not int or not 4026531840 <= self.station_id <= 4294967295:
            raise ValueError('Use a test station ID in [0xF0000000,0xFFFFFFFF]')
        if self.target_lanelet:
            if not isinstance(self.target_lanelet, str) or not self.target_lanelet.isdecimal() or int(self.target_lanelet) <= 0:
                raise ValueError('Optional target lanelet must be one positive integer')
        return self


@dataclass(frozen=True)
class Ego:
    x: float
    y: float
    z: float
    yaw: float
    speed: float
    receipt: float
    frame: str = 'map'
    stamp_age_s: float = 0.

    def validate(self, now):
        if not all(math.isfinite(v) for v in (self.x, self.y, self.z, self.yaw, self.speed, self.receipt, self.stamp_age_s)):
            raise ValueError('Nonfinite ego pose/velocity')
        if self.frame != 'map' or self.speed < 0:
            raise ValueError('Ego must have a map-frame pose and nonnegative speed')
        if not 0 <= now-self.receipt <= .5 or not -.2 <= self.stamp_age_s <= 1.:
            raise ValueError(f'Missing or stale localization (receipt_age={now-self.receipt:.3f}s, stamp_age={self.stamp_age_s:.3f}s)')


class World:
    def __init__(self, graph, route_ids, projector, shoulder_screen=None):
        self.graph, self.route_ids, self.projector = graph, list(route_ids), projector
        self.shoulder_screen = shoulder_screen
        self.version = 0

    def route(self, back):
        if self.graph is None:
            raise ValueError('Missing vector map')
        if not self.route_ids:
            raise ValueError('Missing active route')
        if self.projector is None:
            raise ValueError('Missing valid live map projector')
        if len(set(self.route_ids)) != len(self.route_ids):
            raise ValueError('Repeated route lanelets are ambiguous')
        lanes = self.graph.lanes
        for lid in self.route_ids:
            if lid not in lanes:
                raise ValueError(f'Route lanelet {lid} is absent from map')
        for a, b in zip(self.route_ids, self.route_ids[1:]):
            if b not in lanes[a].succ or math.dist(lanes[a].center[-1], lanes[b].center[0]) > 2:
                raise ValueError('Active route is disconnected')
        pts, ids = build_centerline(self.route_ids, lambda i: lanes[i].center,
                                   lambda i: lanes[i].pred, back, max_back_lanelets=100)
        return PolylinePath(pts), ids

    def construct(self, c, ego):
        route, _ = self.route(c.gap_m + 20)
        es = route.project(ego.x, ego.y)
        if not 0 <= es <= route.length or math.dist(route.pose_at(es)[:2], (ego.x, ego.y)) > 4:
            raise ValueError('Ego is not on the active route')
        if abs(math.remainder(route.pose_at(es)[2]-ego.yaw, 2*math.pi)) > .6:
            raise ValueError('Ego heading disagrees with active route')
        path, direction, conflict = route, 1., None
        behind = c.scenario.startswith('behind')
        start = es-c.gap_m if behind else es+c.gap_m
        if c.scenario == 'wrong_way':
            direction = -1.
        if c.scenario == 'oncoming':
            if not c.target_lanelet:
                raise ValueError('Select a mapped opposite-direction target lanelet')
            lane = self.graph.lanes.get(int(c.target_lanelet))
            if lane is None or lane.subtype != 'road':
                raise ValueError('Target must be a mapped road lanelet')
            path = PolylinePath(lane.center)
            # Choose mapped oncoming position nearest the requested route station.
            target = route.pose_at(start)
            start = path.project(*target[:2])
            px, py, heading = path.pose_at(start)
            reference = route.pose_at(route.project(px, py))
            if abs(math.remainder(heading-reference[2], 2*math.pi)) < math.pi-.6:
                raise ValueError('Target lane is not opposite-direction')
            if math.dist((px, py), reference[:2]) > 12 or abs(route.project(px, py)-(es+c.gap_m)) > 5:
                raise ValueError('Opposite lane does not cover the requested gap')
        if c.scenario == 'crossing':
            if not c.target_lanelet:
                raise ValueError('Select a mapped crossing target lanelet')
            lane = self.graph.lanes.get(int(c.target_lanelet))
            if lane is None or lane.subtype != 'road':
                raise ValueError('Crossing target must be a mapped road lanelet')
            path = PolylinePath(lane.center)
            hit = first_conflict(path, route, es, radius=2., step=.5)
            if hit is None:
                raise ValueError('Target lane has no conflict ahead on the active route')
            ps, rs = hit
            angle = abs(math.remainder(path.pose_at(ps)[2]-route.pose_at(rs)[2], 2*math.pi))
            if not .4 < angle < math.pi-.4:
                raise ValueError('Target lane is parallel; no consistent crossing')
            start = ps-c.gap_m
            conflict = dict(x=path.pose_at(ps)[0], y=path.pose_at(ps)[1], route_s=rs)
        if c.scenario in ('behind_shoulder', 'behind_no_shoulder'):
            if self.shoulder_screen is None:
                raise ValueError('Shoulder presets disabled: verified shoulder/occupancy screening is unavailable')
            screened = self.shoulder_screen(ego)
            if not screened.get('verified'):
                raise ValueError('Shoulder presets disabled: ' + screened.get('reason', 'screening unavailable'))
            has = bool(screened.get('candidates'))
            if has != (c.scenario == 'behind_shoulder'):
                raise ValueError('Live map/route does not satisfy the requested shoulder condition')
        if not 0 <= start <= path.length:
            raise ValueError('Requested gap is outside mapped lanelet geometry; extrapolation is disabled')
        sx, sy, _ = path.offset(start, c.lateral_m)
        if not self.contains(sx, sy):
            raise ValueError('Spawn is outside mapped road/shoulder polygons; select a consistent gap/offset')
        if c.scenario == 'roadside' and self.graph.shoulder_at(sx, sy) is None:
            raise ValueError('Roadside preset requires the spawn center inside a mapped shoulder')
        if c.scenario in ('roadside', 'obstructing'):
            yaw = path.pose_at(start)[2]
            corners = [(sx+dx*math.cos(yaw)-dy*math.sin(yaw), sy+dx*math.sin(yaw)+dy*math.cos(yaw))
                       for dx, dy in [(-3.5, -1.2), (3.5, -1.2), (3.5, 1.2), (-3.5, 1.2)]]
            roads = [lane.left+list(reversed(lane.right)) for lane in self.graph.lanes.values()
                     if lane.subtype == 'road' and len(lane.left) >= 2 and len(lane.right) >= 2]
            overlaps = any(polygons_overlap(corners, poly) for poly in roads)
            if (c.scenario == 'obstructing') != overlaps:
                raise ValueError('Mapped vehicle footprint does not match the requested roadside/obstruction condition')
        return route, path, start, direction, conflict

    def contains(self, x, y):
        return any(_point_in_polygon(x, y, lane.left+list(reversed(lane.right)))
                   for lane in self.graph.lanes.values() if len(lane.left) >= 2 and len(lane.right) >= 2)


def diagnostic_json(value):
    """Missing/nonfinite diagnostic measurements are null, never invalid JSON."""
    if isinstance(value, float) and not math.isfinite(value):
        return None
    if isinstance(value, dict):
        return {k: diagnostic_json(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [diagnostic_json(v) for v in value]
    return value


class Recorder:
    def __init__(self, root, config):
        self.path = Path(root) / (datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S.%fZ') + '_' + uuid.uuid4().hex[:8])
        self.path.mkdir(parents=True, exist_ok=False)
        (self.path / 'config.json').write_text(json.dumps(asdict(config), indent=2))
        self.file = (self.path / 'samples.jsonl').open('w')
        self.write(dict(event='start', utc=datetime.now(timezone.utc).isoformat()))

    def write(self, event):
        self.file.write(json.dumps(diagnostic_json(event), allow_nan=False) + '\n')
        self.file.flush()

    def close(self):
        self.file.close()


class Engine:
    def __init__(self, publish, clear, evaluate=lambda *_: {}, log_root=None):
        self.publish, self.clear, self.evaluate, self.log_root = publish, clear, evaluate, log_root
        self.state, self.reason = 'IDLE', ''
        self.latest, self.history = {}, []
        self.lease_id, self.lease_time = None, -math.inf
        self.count, self.recorder = 0, None
        self.isolation_error = 'Isolation has not been verified'
        self.config = None
        self.log_directory = None

    def transition(self, state, reason=''):
        self.state, self.reason = state, reason
        self.history.append(dict(state=state, reason=reason))
        self.history = self.history[-40:]

    def lease(self, station_id, now):
        # An unrelated client cannot keep another scenario alive.
        if self.state in ACTIVE and self.config and station_id != self.config.station_id:
            return
        self.lease_id, self.lease_time = station_id, now

    def prepare(self, c, world, ego, now):
        if self.state in ACTIVE:
            raise ValueError('Another scenario is already active')
        self.transition('VALIDATING')
        try:
            c.validate()
            if self.isolation_error:
                raise ValueError(self.isolation_error)
            if self.lease_id != c.station_id or now-self.lease_time > 3:
                raise ValueError('Operator panel lease is missing/stale')
            if ego is None:
                raise ValueError('Missing localization')
            ego.validate(now)
            if world is None:
                raise ValueError('Missing map and route')
            route, path, start, direction, conflict = world.construct(c, ego)
        except (ValueError, KeyError, TypeError) as exc:
            self.transition('ERROR', str(exc))
            raise ValueError(str(exc)) from exc
        self.config, self.world, self.version = c, world, world.version
        self.route, self.path, self.start, self.direction, self.conflict = route, path, start, direction, conflict
        self.t0, self.next_time, self.count, self.latest = now, now, 0, {}
        self.recorder = Recorder(self.log_root, c) if self.log_root else None
        self.log_directory = str(self.recorder.path) if self.recorder else None
        self.transition('STARTING')
        return dict(config=asdict(c), start_pose=path.offset(start, c.lateral_m), conflict=conflict)

    def finish(self, reason, error=False, canceled=False):
        if self.state not in ACTIVE:
            return
        if canceled:
            self.transition('CANCELLING', reason)
        try:
            self.clear()
        except Exception as exc:
            reason, error = f'{reason}; marker cleanup failed: {exc}', True
        if self.latest:
            self.latest.update(active=False, srm_publishing=False, bsm_publishing=False, actual_rate_hz=0.)
        self.transition('ERROR' if error else 'COMPLETED', reason)
        if self.recorder:
            recorder, self.recorder = self.recorder, None
            try:
                recorder.write(dict(event='end', utc=datetime.now(timezone.utc).isoformat(), reason=reason, state=self.state))
            finally:
                recorder.close()

    def tick(self, ego, now, utc):
        if self.state not in ('STARTING', 'RUNNING'):
            return None
        try:
            if self.isolation_error:
                raise ValueError(self.isolation_error)
            if now-self.lease_time > 3:
                raise ValueError('Operator panel disconnected: lease expired')
            if ego is None:
                raise ValueError('Localization lost')
            ego.validate(now)
            if self.world.version != self.version:
                raise ValueError('Map, projector or active route changed; reconstruct scenario')
            elapsed = now-self.t0
            if elapsed >= self.config.duration_s:
                self.finish('Scenario duration reached')
                return None
            if now < self.next_time:
                return None
            c = self.config
            station = self.start+self.direction*c.speed_mps*elapsed
            if not 0 <= station <= self.path.length:
                self.finish('Mapped path end reached; no extrapolation')
                return None
            x, y, yaw = self.path.offset(station, c.lateral_m)
            if self.direction < 0:
                yaw = math.remainder(yaw+math.pi, 2*math.pi)
            if not self.world.contains(x, y):
                self.finish('Virtual vehicle left mapped road/shoulder polygons')
                return None
            es = self.route.project(ego.x, ego.y)
            rx, ry, route_yaw = self.route.pose_at(es)
            if not 0 <= es <= self.route.length or math.hypot(ego.x-rx, ego.y-ry) > 4. or abs(math.remainder(ego.yaw-route_yaw, 2*math.pi)) > .6:
                raise ValueError('Ego left the captured route/heading corridor')
            amb_s = self.route.project(x, y)
            s_rel = amb_s-es
            _, _, tangent = self.route.pose_at(amb_s)
            v_along = c.speed_mps*math.cos(yaw-tangent)
            # Catch-up is distinct from the unchanged classifier tau: behind uses gap/v_a.
            closing = v_along-ego.speed if s_rel < 0 else ego.speed-v_along
            distance = math.hypot(x-ego.x, y-ego.y)
            lateral = -(x-ego.x)*math.sin(ego.yaw)+(y-ego.y)*math.cos(ego.yaw)
            catchup = abs(s_rel)/closing if closing > .01 else None
            lat, lon = self.world.projector.inverse(x, y)
            heading = (90-math.degrees(yaw)) % 360
            messages = {}
            if c.output_format in ('srm', 'both'):
                messages['srm'] = srm_builder.build_srm(lat=lat, lon=lon, station_id=c.station_id,
                    intersection='vehicle_shadow_test', heading_deg=heading, speed_mps=c.speed_mps,
                    source_utc=utc, msg_count=self.count, position=True, elevation_m=ego.z)
            if c.output_format in ('bsm', 'both'):
                messages['bsm'] = bsm_builder.build_bsm(lat=lat, lon=lon, station_id=c.station_id,
                    source_utc=utc, msg_count=self.count, heading_deg=heading, speed_mps=c.speed_mps,
                    elevation_m=ego.z, response_type=c.response_type, siren_active=c.siren,
                    accuracy_m=c.accuracy_m, width_m=2.4, length_m=7.)
            algorithm = self.evaluate(messages, self.world, ego, now, utc)
            self.latest = dict(active=True, utc=utc, ego=asdict(ego), station_id=c.station_id,
                x=x, y=y, z=ego.z, yaw=yaw, speed_mps=c.speed_mps, heading_deg=heading,
                relative_longitudinal_m=s_rel, relative_lateral_m=lateral, distance_m=distance,
                closing_speed_mps=closing, relative_catchup_time_s=catchup,
                algorithm=algorithm, elapsed_s=elapsed, count=self.count+1,
                srm_publishing='srm' in messages, bsm_publishing='bsm' in messages,
                rate_hz=c.rate_hz, actual_rate_hz=(self.count/elapsed if elapsed > 0 else None),
                conflict=self.conflict)
            # Publication occurs only after every prerequisite and evaluation succeeded.
            self.publish(messages, self.latest)
            self.count += 1
            self.next_time = now+1/c.rate_hz
            self.transition('RUNNING') if self.state == 'STARTING' else None
            if self.recorder:
                self.recorder.write(self.latest)
            moving_pass = (c.scenario.startswith('behind') and s_rel >= c.pass_m or
                           c.scenario in ('wrong_way', 'oncoming') and s_rel <= -c.pass_m)
            stationary_pass = c.speed_mps == 0 and s_rel <= -c.pass_m
            if moving_pass or stationary_pass:
                self.finish('Pass distance reached')
            return self.latest
        except Exception as exc:
            self.finish(str(exc), error=True)
            return None
