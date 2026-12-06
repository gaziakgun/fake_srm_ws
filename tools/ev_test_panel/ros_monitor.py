"""SIM ONLY. Read-only ROS side of the panel: subscriptions, graph checks and the safety
lock. This node creates subscriptions only; it never publishes and never calls a service
(every action goes through the commands in commands.py)."""
import collections
import json
import math
import os
import threading
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, HistoryPolicy
from rosidl_runtime_py.utilities import get_message

import commands as C

STATUS = '/v2x/emergency_yield/status'
HEARTBEAT = '/v2x/emergency_yield/heartbeat'
SUPERVISOR = '/v2x/emergency_yield/supervisor/status'
ACTION = '/simulate_emergency_approach'
LATERAL = '/planning/scenario_planning/lane_driving/behavior_planning/behavior_path_planner/input/lateral_offset'
BPP_OUT = '/planning/scenario_planning/lane_driving/behavior_planning/path_with_lane_id'
WATCHDOG_SOURCE = 'cuip_v2x_emergency_yield_watchdog'
OWN_SOURCE = 'cuip_v2x_emergency_yield'
# Any of these node names means a real vehicle / non-planning-sim stack: everything is locked.
VEHICLE_MARKERS = ('pacmod', 'vehicle_interface', 'carla', 'socketcan', 'can_bridge', 'ros_bridge')

TOPICS = {  # key: (topic, message type or None = from the graph)
    'status': (STATUS, 'std_msgs/msg/String'),
    'hb': (HEARTBEAT, 'std_msgs/msg/String'),
    'sup': (SUPERVISOR, 'std_msgs/msg/String'),
    'bsm': ('/v2x/bsm', 'std_msgs/msg/String'),
    'srm': ('/v2x/srm', 'std_msgs/msg/String'),
    'odom': ('/localization/kinematic_state', 'nav_msgs/msg/Odometry'),
    'opmode': ('/api/operation_mode/state', 'autoware_adapi_v1_msgs/msg/OperationModeState'),
    'mrm': ('/system/fail_safe/mrm_state', None),
    'stopped': ('/control/vehicle_cmd_gate/is_stopped', 'tier4_control_msgs/msg/IsStopped'),
    'maxv': ('/planning/scenario_planning/max_velocity', None),
    'factors': ('/planning/planning_factors/v2x_emergency_yield', None),
    'lateral': (LATERAL, None),
    'bpp': (BPP_OUT, None),
    'fb': (ACTION + '/_action/feedback', 'ACTION_FEEDBACK'),
    'goal_status': (ACTION + '/_action/status', 'action_msgs/msg/GoalStatusArray'),
}
MRM_STATES = {0: 'UNKNOWN', 1: 'NORMAL', 2: 'MRM_OPERATING', 3: 'MRM_SUCCEEDED', 4: 'MRM_FAILED'}
OP_MODES = {0: 'UNKNOWN', 1: 'STOP', 2: 'AUTONOMOUS', 3: 'LOCAL', 4: 'REMOTE'}


def flat_tracks(tracks):
    tracks = list(tracks.values()) if isinstance(tracks, dict) else (tracks or [])
    return [x for t in tracks for x in (t.get('tracks', []) if 'cluster' in t else [t])]


def yield_process():
    """(pid, params file) of the local emergency_yield node process, or (None, None)."""
    for pid in os.listdir('/proc'):
        if not pid.isdigit():
            continue
        try:
            with open(f'/proc/{pid}/cmdline', 'rb') as f:
                args = f.read().split(b'\0')
        except OSError:
            continue
        args = [a.decode(errors='replace') for a in args if a]
        if args and any(a.endswith('lib/cuip_v2x_emergency_yield/emergency_yield') for a in args[:2]):
            params = [args[i+1] for i, a in enumerate(args[:-1]) if a == '--params-file']
            return int(pid), params
    return None, None


class Monitor:
    def __init__(self):
        rclpy.init()
        self.node = rclpy.create_node('ev_test_panel_monitor')
        self.lock = threading.Lock()
        self.d = {}           # key -> latest decoded value
        self.t = {}           # key -> monotonic receipt time
        self.rates = {k: collections.deque(maxlen=200) for k in ('bsm', 'srm')}
        self.subs = {}
        self.nodes = set()
        self.graph = {}
        self.lock_state = (False, 'starting')
        self.history = collections.deque(maxlen=3000)   # (t, ego v, gap, tau) for the plot
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.node.create_timer(1.0, self._graph_tick)
        self.node.create_timer(0.2, self._history_tick)
        self.thread = threading.Thread(target=self._spin, daemon=True)
        self.thread.start()

    def _spin(self):
        try:
            self.executor.spin()
        except Exception:   # shutdown
            pass

    def shutdown(self):
        try:
            self.executor.shutdown()
            self.node.destroy_node()
            rclpy.shutdown()
        except Exception:
            pass

    # ---------------- subscriptions ----------------
    def _qos(self, topic):
        pubs = self.node.get_publishers_info_by_topic(topic)
        best = any(p.qos_profile.reliability == ReliabilityPolicy.BEST_EFFORT for p in pubs)
        latched = bool(pubs) and all(p.qos_profile.durability == DurabilityPolicy.TRANSIENT_LOCAL for p in pubs)
        return QoSProfile(depth=10, history=HistoryPolicy.KEEP_LAST,
                          reliability=ReliabilityPolicy.BEST_EFFORT if best else ReliabilityPolicy.RELIABLE,
                          durability=DurabilityPolicy.TRANSIENT_LOCAL if latched else DurabilityPolicy.VOLATILE)

    def _subscribe(self, key, topic, typ, types):
        if key in self.subs or topic not in types or self.node.count_publishers(topic) == 0:
            return      # wait for a publisher, so the QoS below matches it
        try:
            if typ == 'ACTION_FEEDBACK':
                from fake_srm_interfaces.action import SimulateEmergencyApproach
                cls = SimulateEmergencyApproach.Impl.FeedbackMessage
            else:
                cls = get_message(typ or types[topic][0])
        except (ImportError, AttributeError, ValueError):
            return
        self.subs[key] = self.node.create_subscription(cls, topic, lambda m, k=key: self._cb(k, m), self._qos(topic))

    def _cb(self, key, msg):
        now = time.monotonic()
        try:
            value = self._decode(key, msg)
        except (ValueError, AttributeError, TypeError):
            value = None
        with self.lock:
            self.t[key] = now
            if key in self.rates:
                self.rates[key].append(now)
            if value is not None:
                self.d[key] = value

    @staticmethod
    def _decode(key, m):
        if key in ('status', 'hb', 'sup'):
            return json.loads(m.data)
        if key in ('bsm', 'srm'):
            return True
        if key == 'odom':
            p = m.pose.pose.position
            return dict(v=m.twist.twist.linear.x, x=p.x, y=p.y)
        if key == 'opmode':
            return dict(mode=OP_MODES.get(m.mode, str(m.mode)), auto_ok=m.is_autonomous_mode_available,
                        transition=m.is_in_transition)
        if key == 'mrm':
            return dict(state=MRM_STATES.get(m.state, str(m.state)), behavior=getattr(m, 'behavior', None))
        if key == 'stopped':
            return dict(data=m.data, sources=list(m.requested_sources))
        if key == 'maxv':
            return dict(v=m.max_velocity, sender=m.sender)
        if key == 'factors':
            return [dict(behavior=f.behavior, detail=getattr(f, 'detail', ''), module=f.module) for f in m.factors]
        if key == 'lateral':
            return float(m.lateral_offset)
        if key == 'bpp':
            return True
        if key == 'fb':
            f = m.feedback
            return {k: getattr(f, k) for k in ('gap_m', 'distance_m', 'passed', 'ambulance_speed_mps', 'ego_speed_mps',
                                               'time_to_reach_s', 'ambulance_x', 'ambulance_y',
                                               'ambulance_heading_deg', 'srm_count')}
        if key == 'goal_status':
            return [s.status for s in m.status_list]
        return None

    # ---------------- graph, lock ----------------
    def _graph_tick(self):
        try:
            names = {(ns.rstrip('/') + '/' + n) for n, ns in self.node.get_node_names_and_namespaces()}
            types = dict(self.node.get_topic_names_and_types())
        except Exception:
            return
        for key, (topic, typ) in TOPICS.items():
            self._subscribe(key, topic, typ, types)
        g = dict(
            sim=any(n.endswith('/simple_planning_simulator') for n in names),
            vehicle=sorted(n for n in names if any(v in n.lower() for v in VEHICLE_MARKERS)),
            autoware=any(n.endswith('/vehicle_cmd_gate') for n in names),
            bpp=any(n.endswith('/behavior_path_planner') for n in names),
            map=self.node.count_publishers('/map/vector_map') > 0,
            generator=self.node.count_publishers(ACTION + '/_action/feedback') > 0,
            supervisor=any(n.endswith('/yield_supervisor') or 'supervisor' in n.split('/')[-1] for n in names))
        pid, params = yield_process()
        g.update(yield_pid=pid, yield_params=params)
        with self.lock:
            self.nodes, self.graph = names, g
            self.lock_state = self._lock(g)

    def _lock(self, g):
        if g['vehicle']:
            return False, 'vehicle/bridge node present: ' + ', '.join(g['vehicle'][:3])
        if not g['sim']:
            return False, 'planning simulator (simple_planning_simulator) not running'
        if g['yield_pid'] is None:
            return False, 'yield node not running'
        params = g['yield_params'] or []
        # launch passes the profile file first, then its own generated overrides (/tmp/launch_params_*)
        if not params or not params[0].endswith('/' + C.SIM_PROFILE) or \
                any(os.path.basename(p).endswith('.yaml') and not p.endswith('/' + C.SIM_PROFILE) for p in params[1:]):
            return False, f'yield node profile is not {C.SIM_PROFILE}: {g["yield_params"]}'
        st = self.d.get('status')
        if st is None or time.monotonic() - self.t.get('status', 0) > 2.0:
            return False, 'no yield node status'
        ev = st.get('ev_classifier') or {}
        if not (ev.get('enabled') and (ev.get('move_over') or {}).get('enabled')):
            return False, 'loaded profile is not the sim profile (classifier/Move Over not enabled)'
        return True, 'sim + sim profile verified'

    def _history_tick(self):
        s = self.snapshot()
        self.history.append((time.monotonic(), s['ego_v'], s['gap'], s['tau']))

    # ---------------- snapshot ----------------
    def age(self, key):
        t = self.t.get(key)
        return None if t is None else time.monotonic() - t

    def rate(self, key):
        now = time.monotonic()
        q = [t for t in self.rates[key] if now - t <= 2.0]
        return len(q) / 2.0

    def snapshot(self):
        """Flat dict used by the UI, the scenario runner and the checks."""
        with self.lock:
            d, g = dict(self.d), dict(self.graph)
            ages = {k: self.age(k) for k in TOPICS}
            rates = {k: self.rate(k) for k in self.rates}
            lock = self.lock_state
        st = d.get('status') if ages['status'] is not None and ages['status'] < 2.0 else None
        ev = (st or {}).get('ev_classifier') or {}
        tracks = flat_tracks(ev.get('tracks'))
        focus = ev.get('yield_station') or ev.get('focus_station')
        track = next((t for t in tracks if t.get('station') == focus), tracks[0] if tracks else None)
        hb = d.get('hb') if ages['hb'] is not None else None
        sup = d.get('sup')
        fb_fresh = ages['fb'] is not None and ages['fb'] < 1.0
        fb = d.get('fb') if fb_fresh else None
        goal_active = any(s in (1, 2, 3) for s in (d.get('goal_status') or []))
        mo = ev.get('move_over') or {}
        stopped = d.get('stopped') or {}
        odom = d.get('odom') or {}
        trig = None
        if track:
            trig = (ev.get('trigger_time_oncoming_s') if track.get('cls') in ('ONCOMING', 'WRONG_WAY')
                    else ev.get('trigger_time_in_lane_s'))
        return dict(
            lock=lock, graph=g, ages=ages, rates=rates, raw=d,
            status=st, ev=ev, track=track, tracks=tracks, state=(st or {}).get('state'),
            reason=(st or {}).get('reason'), cls=(track or {}).get('cls'), tau=(track or {}).get('tau_s'),
            trigger_time=trig, limit=ev.get('velocity_limit_mps'), limit_src=ev.get('velocity_limit_source'),
            mo=mo, mo_state=mo.get('state'), clearance=((mo.get('scene') or {}).get('clearance_m')),
            hb=hb, hb_age=ages['hb'], hb_mode=(hb or {}).get('mode'), hb_pid=(hb or {}).get('pid'),
            sup=sup, alarm=bool((sup or {}).get('alarm')), mrm=(d.get('mrm') or {}).get('state'),
            stopped_sources=stopped.get('sources', []), ego_v=odom.get('v'), ego_xy=(odom.get('x'), odom.get('y')),
            opmode=(d.get('opmode') or {}).get('mode'), auto_ok=(d.get('opmode') or {}).get('auto_ok'),
            maxv=d.get('maxv'), lateral=d.get('lateral'), factors=d.get('factors') or [],
            fb=fb, gap=(fb or {}).get('gap_m'), goal_active=goal_active)

    def brief(self, s):
        """status_brief.py's one-line summary."""
        st = s['status']
        if not st:
            return 'no status'
        t = s['track']
        track = (f"track {t.get('station')} {t.get('cls')} {t.get('response')} tau={t.get('tau_s')} "
                 f"s_rel={t.get('s_rel_m')} d_lat={t.get('d_lat_m')}") if t else 'no track'
        lim = s['limit']
        return (f"{st.get('state'):<22} {track} | lim={None if lim is None else round(lim, 1)} "
                f"src={s['limit_src']} mo={s['mo_state']} | {st.get('reason')}")


def finite(v):
    return isinstance(v, (int, float)) and math.isfinite(v)
