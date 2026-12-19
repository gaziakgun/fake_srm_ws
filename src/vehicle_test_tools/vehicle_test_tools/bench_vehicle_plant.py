"""BENCH ONLY — NO PHYSICAL VEHICLE. Simulated longitudinal vehicle plant of the stop-bridge bench (H2 S3).

Runs only in the EMULATED vehicle domain of the isolated bench (a reserved localhost test domain in
[128,232]; operational domains such as 5 are refused before anything starts). It stands in for the parts
of Autoware and of the vehicle that the real vehicle_cmd_gate and the coordinator need, exactly as the
yield H1b fixture does:

* publishes MRM state (NORMAL unless told otherwise), engage, /system and /api operation mode
  (AUTONOMOUS), routing state, map projector info, the route over bench_world's synthetic road, a
  60-point trajectory, the trajectory follower's command (cruise speed, P control on speed) and the
  ego odometry;
* subscribes to the REAL gate's output /control/command/control_cmd and integrates it: the commanded
  acceleration passes a first-order actuator lag (tau) to the simulated acceleration, which integrates
  to speed (never negative) and position along +x. A zero velocity field with a non-negative
  acceleration is treated as -1.5 m/s^2 (the gate's moderate-stop velocity rule, as in H1b). A gate
  command older than 0.2 s is NOT replaced by a stop: the plant holds its speed, like the reviewed
  development DBW copy, which has no stale-command timeout (HIL_VALIDATION.md §9.4).

It has no service, no client, and never publishes is_stopped, set_stop or a gate output. Test commands
arrive as JSON lines on stdin. Every 20 ms step is written to a JSONL log for the plots; a JSON status
is published on /v2x_vehicle_test/bench/plant_status.
"""
import argparse
import json
import math
import os
import sys
import threading
import time

PLANT_NODE = 'vehicle_test_bench_plant'
STATUS_TOPIC = '/v2x_vehicle_test/bench/plant_status'
STEP_S, SLOW_S = .02, .1
STALE_COMMAND_S = .2
STANDSTILL_MPS, STANDSTILL_S = .15, 1.
MODES = {'AUTONOMOUS', 'LOCAL', 'STOP'}


class Plant:
    """Pure longitudinal model (unit-testable)."""

    def __init__(self, x=500., speed=8., cruise=8., tau=.2):
        self.tau = tau
        self.reset(x, speed, cruise)

    def reset(self, x=500., speed=8., cruise=8.):
        self.x, self.speed, self.cruise = float(x), float(speed), float(cruise)
        self.a_cmd = self.a_lag = self.a_actual = 0.
        self.below_since = None

    def follower_command(self):
        """(velocity, acceleration) of the trajectory follower stand-in."""
        return self.cruise, max(-1., min(1., self.cruise - self.speed))

    def step(self, dt, command, now):
        """``command``: (velocity, acceleration) of the gate output, or None if stale/absent."""
        if command is None:
            self.a_cmd = 0.                     # stale gate output: hold speed (no stale-command timeout)
        else:
            velocity, acceleration = command
            self.a_cmd = -1.5 if velocity == 0. and acceleration >= 0. else acceleration
        self.a_lag += (self.a_cmd - self.a_lag) * min(1., dt / self.tau)
        before = self.speed
        self.speed = max(0., self.speed + self.a_lag * dt)
        self.a_actual = (self.speed - before) / dt
        self.x += self.speed * dt
        if self.speed < STANDSTILL_MPS:
            self.below_since = now if self.below_since is None else self.below_since
        else:
            self.below_since = None
        return self.standstill(now)

    def standstill(self, now):
        return self.below_since is not None and now - self.below_since >= STANDSTILL_S


def refusal(vehicle_domain, environ):
    from .stop_bridge import bench_environment_error
    if type(vehicle_domain) is not int or not 128 <= vehicle_domain <= 232:
        return (f'bench plant: the vehicle domain must be an emulated bench domain in [128,232] (got '
                f'{vehicle_domain!r}); operational vehicle domains such as 5 are refused. Nothing was started.')
    error = bench_environment_error(environ)
    return error + ' Nothing was started.' if error else ''


def arguments(argv=None):
    parser = argparse.ArgumentParser(description='BENCH ONLY simulated vehicle plant (emulated vehicle domain)')
    parser.add_argument('--vehicle-domain', type=int, required=True)
    parser.add_argument('--log-file', required=True)
    parser.add_argument('--cruise', type=float, default=8.)
    parser.add_argument('--start-x', type=float, default=None)
    parser.add_argument('--tau', type=float, default=.2)
    return parser.parse_args(argv)


def main(argv=None):
    args = arguments(argv)
    text = refusal(args.vehicle_domain, os.environ)
    if text:
        raise SystemExit(text)
    if not (0. < args.cruise <= 15. and .05 <= args.tau <= 1.):
        raise SystemExit('bench plant: cruise must be in (0, 15] m/s and tau in [0.05, 1] s. Nothing was started.')
    from rclpy.context import Context
    from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from autoware_adapi_v1_msgs.msg import MrmState, OperationModeState, RouteState
    from autoware_control_msgs.msg import Control
    from autoware_planning_msgs.msg import LaneletRoute, Trajectory, TrajectoryPoint
    from autoware_map_msgs.msg import MapProjectorInfo
    from autoware_vehicle_msgs.msg import Engage
    from nav_msgs.msg import Odometry
    from std_msgs.msg import String
    from . import bench_world as W

    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
    context = Context()
    context.init(args=[], domain_id=args.vehicle_domain)
    node = Node(PLANT_NODE, context=context, enable_rosout=False, start_parameter_services=False,
                use_global_arguments=False)
    pub = node.create_publisher
    p = dict(projector=pub(MapProjectorInfo, '/map/map_projector_info', latched),
             route=pub(LaneletRoute, '/planning/mission_planning/route', latched),
             route_state=pub(RouteState, '/api/routing/state', latched),
             api_mode=pub(OperationModeState, '/api/operation_mode/state', latched),
             sys_mode=pub(OperationModeState, '/system/operation_mode/state', latched),
             engage=pub(Engage, '/autoware/engage', latched),
             mrm=pub(MrmState, '/system/fail_safe/mrm_state', 1),
             auto=pub(Control, '/control/trajectory_follower/control_cmd', 1),
             emergency=pub(Control, '/system/emergency/control_cmd', 1),
             odom=pub(Odometry, '/localization/kinematic_state', 1),
             traj=pub(Trajectory, '/planning/scenario_planning/trajectory', 1),
             status=pub(String, STATUS_TOPIC, 10))
    plant = Plant(args.start_x if args.start_x is not None else W.EGO_START_X, args.cruise, args.cruise, args.tau)
    lock = threading.Lock()
    s = dict(out=None, out_rx=-math.inf, mrm=False, ego=True, traj=True, mode='AUTONOMOUS', mode_sent=None,
             cmd_count=0, commands=0)
    log = open(args.log_file, 'a', buffering=1)
    p['projector'].publish(W.projector_message())
    p['route'].publish(W.route_message())
    p['route_state'].publish(RouteState(state=RouteState.SET))

    def on_out(msg):
        with lock:
            s['out'], s['out_rx'] = msg, time.monotonic()
            s['cmd_count'] += 1

    node.create_subscription(Control, '/control/command/control_cmd', on_out, latched)

    def step():
        now = time.monotonic()
        with lock:
            out = s['out'] if now - s['out_rx'] < STALE_COMMAND_S else None
            command = (out.longitudinal.velocity, out.longitudinal.acceleration) if out is not None else None
            standstill = plant.step(STEP_S, command, now)
            x, speed = plant.x, plant.speed
            record = dict(t=time.time(), mono=now, x=round(x, 4), speed=round(speed, 4),
                          a_cmd=round(plant.a_cmd, 4), a_sim=round(plant.a_actual, 4), a_lag=round(plant.a_lag, 4),
                          gate_velocity=None if out is None else round(out.longitudinal.velocity, 4),
                          gate_acceleration=None if out is None else round(out.longitudinal.acceleration, 4),
                          gate_cmd_age_s=None if s['out'] is None else round(now - s['out_rx'], 4),
                          gate_cmd_fresh=out is not None, standstill=standstill, mrm=s['mrm'], mode=s['mode'],
                          cruise=plant.cruise)
            mrm, ego_on = s['mrm'], s['ego']
        log.write(json.dumps(record) + '\n')
        stamp = node.get_clock().now().to_msg()
        velocity, acceleration = plant.follower_command()
        cmd = Control(stamp=stamp)
        cmd.longitudinal.stamp = stamp
        cmd.longitudinal.velocity, cmd.longitudinal.acceleration = velocity, acceleration
        p['auto'].publish(cmd)
        if mrm:
            em = Control(stamp=stamp)
            em.longitudinal.velocity, em.longitudinal.acceleration = 0., -2.4
            p['emergency'].publish(em)
        if ego_on:
            odom = Odometry()
            odom.header.stamp, odom.header.frame_id, odom.child_frame_id = stamp, 'map', 'base_link'
            odom.pose.pose.position.x = x
            odom.pose.pose.orientation.w = 1.
            odom.twist.twist.linear.x = speed
            p['odom'].publish(odom)
        step.last = record

    step.last = {}

    def slow():
        stamp = node.get_clock().now().to_msg()
        with lock:
            mrm, mode, traj_on, x = s['mrm'], s['mode'], s['traj'], plant.x
            cruise = plant.cruise
        if mrm:
            p['mrm'].publish(MrmState(stamp=stamp, state=MrmState.MRM_OPERATING, behavior=MrmState.EMERGENCY_STOP))
        else:
            p['mrm'].publish(MrmState(stamp=stamp, state=MrmState.NORMAL, behavior=MrmState.NONE))
        p['engage'].publish(Engage(engage=True))        # the gate's engage subscription is volatile
        code = dict(AUTONOMOUS=OperationModeState.AUTONOMOUS, LOCAL=OperationModeState.LOCAL,
                    STOP=OperationModeState.STOP)[mode]
        enabled = mode == 'AUTONOMOUS'
        if s['mode_sent'] != mode:                       # event-driven, as Autoware publishes it
            p['api_mode'].publish(OperationModeState(mode=code, is_autoware_control_enabled=enabled,
                                                     is_autonomous_mode_available=True, stamp=stamp))
            s['mode_sent'] = mode
        p['sys_mode'].publish(OperationModeState(mode=code, is_autoware_control_enabled=enabled, stamp=stamp))
        if traj_on:
            traj = Trajectory()
            traj.header.stamp, traj.header.frame_id = stamp, 'map'
            for i in range(60):
                point = TrajectoryPoint()
                point.pose.position.x = x - 2. + 2. * i
                point.pose.orientation.w = 1.
                point.longitudinal_velocity_mps = cruise
                traj.points.append(point)
            p['traj'].publish(traj)
        status = dict(step.last, bench_only=True, label='BENCH ONLY — NO PHYSICAL VEHICLE', node=PLANT_NODE,
                      vehicle_domain=args.vehicle_domain, tau_s=plant.tau, ego_published=s['ego'],
                      trajectory_published=traj_on, commands_applied=s['commands'], gate_commands=s['cmd_count'])
        p['status'].publish(String(data=json.dumps(status)))

    node.create_timer(STEP_S, step)
    node.create_timer(SLOW_S, slow)

    def commands():
        for line in sys.stdin:
            try:
                c = json.loads(line)
                with lock:
                    kind = c['cmd']
                    if kind == 'reset':
                        plant.reset(c.get('x', W.EGO_START_X), c.get('speed', plant.cruise),
                                    c.get('cruise', plant.cruise))
                    elif kind == 'cruise':
                        plant.cruise = float(c['v'])
                    elif kind in ('mrm', 'ego', 'traj'):
                        s[kind] = bool(c['on'])
                    elif kind == 'mode' and c['mode'] in MODES:
                        s['mode'] = c['mode']
                    else:
                        raise ValueError(kind)
                    s['commands'] += 1
                log.write(json.dumps(dict(t=time.time(), mono=time.monotonic(), event='command', command=c)) + '\n')
            except (ValueError, KeyError, TypeError) as exc:
                print(f'[bench plant] ignored command {line.strip()[:80]!r}: {exc}', flush=True)

    threading.Thread(target=commands, daemon=True).start()
    executor = MultiThreadedExecutor(num_threads=2, context=context)
    executor.add_node(node)
    print(f'[bench plant] BENCH ONLY — NO PHYSICAL VEHICLE: emulated vehicle domain {args.vehicle_domain}, '
          f'cruise {args.cruise} m/s, actuator lag {args.tau} s, pid {os.getpid()}', flush=True)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown(timeout_sec=1.)
        node.destroy_node()
        if context.ok():
            context.try_shutdown()
        log.close()


if __name__ == '__main__':
    main()
