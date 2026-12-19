"""BENCH ONLY — NO PHYSICAL VEHICLE. Panel view of the isolated stop-bridge bench (H2 S4).

``summary()`` is pure: it turns the latest bench statuses into the panel's text and the list of operator
interventions. ``BenchMonitor`` holds the panel's two bench-only DDS participants:

* REPLICA domain (node vehicle_test_bench_operator): read-only subscriptions to the coordinator, supervisor,
  both bridges, the relay and the mirrored gate state, plus exactly two Trigger clients, each called only after
  an explicit operator confirmation in the panel: the coordinator's /v2x/emergency_yield/confirm_resume and the
  supervisor's /emergency_yield_supervisor/reset. No set_stop client: no panel button can request or release a
  stop directly, and the backend keeps its own rule of no clients at all.
* EMULATED VEHICLE domain (node vehicle_test_bench_plant_observer): one subscription to the simulated plant's
  status. Refused unless the domain is a reserved bench domain.
"""
import json
import threading
import time

LABEL = 'BENCH ONLY — NO PHYSICAL VEHICLE'
CONFIRM = '/v2x/emergency_yield/confirm_resume'
SUPERVISOR_RESET = '/emergency_yield_supervisor/reset'
STALE_S = 1.5


def _fault_names(faults):
    return [f.get('name') if isinstance(f, dict) else str(f) for f in (faults or [])]


def _fmt(value, digits=2, unit=''):
    if value is None:
        return '—'
    if isinstance(value, float):
        return f'{value:.{digits}f}{unit}'
    return f'{value}{unit}'


def summary(statuses, ages, sample=None, operator_message=''):
    """(text, interventions). ``statuses``: key -> latest dict (coordinator, supervisor, bridge_yield,
    bridge_watchdog, relay, plant, gate); ``ages``: key -> seconds since receipt; ``sample``: the generator's
    latest sample from the backend status (relative distance and time to arrival of the synthetic ambulance)."""
    def fresh(key):
        return statuses.get(key) if ages.get(key, float('inf')) <= STALE_S else None

    c, sup, relay, plant = fresh('coordinator') or {}, fresh('supervisor') or {}, fresh('relay') or {}, fresh('plant') or {}
    gate = statuses.get('gate')
    ack = c.get('stop_acknowledgment') or {}
    standstill = ack.get('standstill') or {}
    ev = c.get('ev_classifier') or {}
    interventions = []
    lines = [f'*** {LABEL} ***  Simulated plant + real Autoware vehicle_cmd_gate in isolated localhost domains.', '']

    lines.append('EMERGENCY VEHICLE')
    tracks = ev.get('tracks') or sup.get('last_tracks') or []
    if tracks:
        for t in tracks[:4]:
            lines.append(f"  station {t.get('station', t.get('station_id'))}: class {t.get('cls', t.get('class'))} "
                         f"response {t.get('response')} distance {_fmt(t.get('distance_m'), 1, ' m')} "
                         f"s_rel {_fmt(t.get('s_rel_m'), 1, ' m')} tau {_fmt(t.get('tau_s'), 1, ' s')}")
    else:
        lines.append('  no tracked emergency vehicle')
    if sample and sample.get('active'):
        lines.append(f"  generator: relative longitudinal {_fmt(sample.get('relative_longitudinal_m'), 1, ' m')}, "
                     f"distance {_fmt(sample.get('distance_m'), 1, ' m')}, time to arrival (catch-up) "
                     f"{_fmt(sample.get('relative_catchup_time_s'), 1, ' s')}, speed {_fmt(sample.get('speed_mps'), 1, ' m/s')}")
    lines.append(f"  coordinator: distance {_fmt(c.get('distance_m'), 1, ' m')}, longitudinal "
                 f"{_fmt(c.get('longitudinal_m'), 1, ' m')}, time to arrival {_fmt(c.get('tta_s'), 1, ' s')}, "
                 f"passed {c.get('ambulance_has_passed')}")

    lines += ['', 'COORDINATOR' + ('' if fresh('coordinator') else '  (STATUS STALE OR MISSING)')]
    lines.append(f"  state {c.get('state')}: {c.get('reason')}")
    lines.append(f"  recommended action {c.get('recommended_action')} | executed BENCH action {c.get('executed_action')} "
                 f"| execution mode {c.get('execution_mode')} ({c.get('deployment_profile')})")
    lines.append(f"  stop ownership {ack.get('ownership_state')} | hold confirmed {ack.get('hold_confirmed')} | response "
                 f"{_fmt(ack.get('response_latency_s'), 3, ' s')} | ownership {_fmt(ack.get('ownership_latency_s'), 3, ' s')}"
                 f" | outcome unknown {ack.get('outcome_unknown')}")
    lines.append(f"  standstill confirmed under own stop: {standstill.get('confirmed_under_own_stop')} | release checks "
                 f"ready {c.get('release_checks_ready')} | resume confirmation required {c.get('resume_confirmation_required')}")
    faults = _fault_names(c.get('faults'))
    lines.append(f"  faults {faults or 'none'}")

    lines += ['', 'SUPERVISOR' + ('' if fresh('supervisor') else '  (STATUS STALE OR MISSING)')]
    sack = sup.get('stop_acknowledgment') or {}
    lines.append(f"  node {sup.get('node_state')} | alarm {sup.get('alarm')} | latch {sup.get('latch_reason')}")
    lines.append(f"  watchdog stop held in gate {sup.get('stop_held_in_gate')} | ownership {sack.get('ownership_state')} | "
                 f"faults {_fault_names(sack.get('faults')) or 'none'} | request error {sup.get('stop_request_error')}")

    lines += ['', 'STOP BRIDGES (bench prototype)']
    for key, title in (('bridge_yield', 'coordinator bridge'), ('bridge_watchdog', 'supervisor bridge')):
        b = fresh(key)
        if not b:
            lines.append(f'  {title}: STATUS STALE OR MISSING')
            interventions.append(f'{title}: no status (bridge not running?) — restart it before relying on this stop path')
            continue
        failing = [k for k, v in (b.get('arm_conditions') or {}).items() if not v.get('ok')]
        counts = (b.get('ledger') or {}).get('counts') or {}
        lines.append(f"  {title}: {b.get('state')} | fault {b.get('latched_fault') or 'none'} | failing {failing or 'none'} "
                     f"| answered {counts.get('answered', 0)} unanswered {counts.get('no_answer', 0)}")
        if b.get('state') == 'DISARMED-FAULT':
            interventions.append(f'{title} DISARMED (latched): this stop path is gone until the bridge is restarted')

    lines += ['', 'RELAY / GATE TRUST (S2)']
    trust = relay.get('gate_trust') or {}
    lines.append(f"  relay ok {relay.get('ok')} | gate trusted {relay.get('gate_trusted')} | session {trust.get('session')} "
                 f"| {relay.get('error') or trust.get('reason') or ''}")
    lines.append(f"  gate sources (mirrored is_stopped): {gate if gate is not None else '—'}")
    if not fresh('relay') or relay.get('ok') is not True or relay.get('gate_trusted') is not True:
        interventions.append('S2 relay unhealthy or gate untrusted: BOTH stop paths are disarmed (D-l)')

    lines += ['', 'SIMULATED PLANT (emulated vehicle domain)' + ('' if fresh('plant') else '  (STATUS STALE OR MISSING)')]
    lines.append(f"  speed {_fmt(plant.get('speed'), 2, ' m/s')} | x {_fmt(plant.get('x'), 1, ' m')} | commanded accel "
                 f"{_fmt(plant.get('a_cmd'), 2, ' m/s²')} | simulated accel {_fmt(plant.get('a_sim'), 2, ' m/s²')} | gate "
                 f"command fresh {plant.get('gate_cmd_fresh')} | standstill {plant.get('standstill')}")

    if faults:
        interventions.append(f'coordinator faults {faults}: release refused; recovery per R1/R2 (bench R1 is split: '
                             'prepare_reset in the replica, reset_stop in the emulated vehicle domain)')
    if sup.get('alarm'):
        interventions.append(f"supervisor alarm: {sup.get('latch_reason') or sup.get('message')} — operator reset needed")
    if ack.get('outcome_unknown'):
        interventions.append('coordinator stop/release outcome UNKNOWN: an unknown outcome does not guarantee a held stop')
    if c.get('ambulance_has_passed') and c.get('release_checks_ready') and c.get('state') == 'WAITING_FOR_AMBULANCE':
        interventions.append('ambulance passed and release checks ready: operator may CONFIRM RESUME (bench)')
    lines += ['', 'OPERATOR INTERVENTION'] + [f'  • {x}' for x in interventions or ['none required']]
    if operator_message:
        lines += ['', 'LAST OPERATOR ACTION', f'  {operator_message}']
    return '\n'.join(lines), interventions


class BenchMonitor:
    def __init__(self, replica_domain, vehicle_domain, shadow_domain):
        from rclpy.context import Context
        from rclpy.executors import MultiThreadedExecutor
        from rclpy.node import Node
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        from std_msgs.msg import String
        from std_srvs.srv import Trigger
        from tier4_control_msgs.msg import IsStopped
        from . import stop_bridge as B
        from . import vehicle_shadow as V
        from .bench_stack import domains_error
        from .bench_vehicle_plant import STATUS_TOPIC
        error = domains_error(vehicle_domain, replica_domain, shadow_domain)
        if error:
            raise SystemExit(error)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.lock = threading.Lock()
        self.latest, self.receipt = {}, {}
        self.message = ''
        self.contexts, self.executors, self.nodes = [], [], []
        for domain in (replica_domain, vehicle_domain):
            ctx = Context()
            ctx.init(args=[], domain_id=domain)
            self.contexts.append(ctx)
        self.replica = Node('vehicle_test_bench_operator', context=self.contexts[0], enable_rosout=False,
                            start_parameter_services=False, use_global_arguments=False)
        self.vehicle = Node('vehicle_test_bench_plant_observer', context=self.contexts[1], enable_rosout=False,
                            start_parameter_services=False, use_global_arguments=False)
        topics = {'coordinator': '/v2x/emergency_yield/status', 'supervisor': '/v2x/emergency_yield/supervisor/status',
                  'bridge_yield': B.status_topic('yield'), 'bridge_watchdog': B.status_topic('watchdog'),
                  'relay': V.RELAY_STATUS}
        for key, topic in topics.items():
            self.replica.create_subscription(String, topic, lambda m, key=key: self._json(key, m), latched)
        self.replica.create_subscription(IsStopped, '/control/vehicle_cmd_gate/is_stopped',
                                         lambda m: self._set('gate', list(m.requested_sources)), latched)
        self.vehicle.create_subscription(String, STATUS_TOPIC, lambda m: self._json('plant', m), 10)
        self.clients = {CONFIRM: self.replica.create_client(Trigger, CONFIRM),
                        SUPERVISOR_RESET: self.replica.create_client(Trigger, SUPERVISOR_RESET)}
        self.Trigger = Trigger
        for ctx, node in zip(self.contexts, (self.replica, self.vehicle)):
            executor = MultiThreadedExecutor(context=ctx, num_threads=2)
            executor.add_node(node)
            threading.Thread(target=executor.spin, daemon=True).start()
            self.executors.append(executor)

    def _set(self, key, value):
        with self.lock:
            self.latest[key], self.receipt[key] = value, time.monotonic()

    def _json(self, key, msg):
        try:
            self._set(key, json.loads(msg.data))
        except ValueError:
            self._set(key, {'error': 'malformed status'})

    def snapshot(self):
        now = time.monotonic()
        with self.lock:
            return dict(self.latest), {k: now - t for k, t in self.receipt.items()}, self.message

    def operator_call(self, name, done=None):
        """Asynchronous operator Trigger (called only after the panel's confirmation dialog)."""
        client = self.clients[name]
        if not client.service_is_ready():
            with self.lock:
                self.message = f'{name}: service unavailable'
            return False
        future = client.call_async(self.Trigger.Request())

        def finished(f):
            try:
                r = f.result()
                text = f'{name}: success={r.success} {r.message}'
            except Exception as exc:       # noqa: BLE001 (report any transport failure to the operator)
                text = f'{name}: failed ({exc})'
            with self.lock:
                self.message = time.strftime('%H:%M:%S ') + text
            if done:
                done(text)
        future.add_done_callback(finished)
        with self.lock:
            self.message = time.strftime('%H:%M:%S ') + f'{name}: requested'
        return True

    def close(self):
        for executor in self.executors:
            executor.shutdown(timeout_sec=2.)
        for node in (self.replica, self.vehicle):
            node.destroy_node()
        for ctx in self.contexts:
            ctx.try_shutdown()
