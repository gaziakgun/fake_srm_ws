"""BENCH ONLY — NO PHYSICAL VEHICLE. Synthetic ambulance -> complete coordinator behind the stop bridges (H2 S3).

The existing generator (backend, simulation-validation profile) publishes synthetic SRM/BSM on its fixed
shadow-domain topics. This delivery forwards the exact payloads, with SimulatorDelivery's unchanged session,
reserved-station, stale and replay rules, to the coordinator's dedicated HIL inputs in the bench REPLICA
domain (/v2x_hil/observations/{srm,bsm}; never /v2x/srm or /v2x/bsm). It holds no client and no service.

Every forwarded message requires (``BenchSink.check``):
* the three bench domains are reserved localhost test domains in [128,232] (bench_stack.domains_error);
* exactly one emergency_yield and one emergency_yield_supervisor in the replica domain, the coordinator
  reporting deployment_profile hil_stop_only and subscribing to both HIL inputs;
* this sink is the only publisher of the HIL inputs; nothing publishes /v2x/srm or /v2x/bsm;
* no vehicle_cmd_gate set_stop service and no vehicle/radio interface node in the replica domain;
* a fresh S2 relay status reporting ok.
Bridge health is deliberately NOT a delivery condition: the bench exists to show what the coordinator,
the supervisor and the gate do when a bridge fails.
"""
import json
import time

from rclpy.node import Node
from std_msgs.msg import String
from fake_srm_generator.srm_builder import srm_qos

from . import vehicle_shadow as V
from .simulator_delivery import HARDWARE, SimulatorDelivery, station_id

TOPICS = {'srm': '/v2x_hil/observations/srm', 'bsm': '/v2x_hil/observations/bsm'}
SINK_NODE = 'vehicle_test_stop_bridge_bench_delivery'
GATE_SERVICE = '/control/vehicle_cmd_gate/set_stop'
RELAY_STALE_S = 1.5
LABEL = 'BENCH ONLY — NO PHYSICAL VEHICLE'


def validate_environment(vehicle, replica, shadow):
    import os
    from .bench_stack import domains_error
    from .stop_bridge import bench_environment_error
    error = domains_error(vehicle, replica, shadow) or bench_environment_error(os.environ)
    if error:
        raise PermissionError('stop-bridge bench delivery: ' + error)


class BenchSink(Node):
    """Two fixed HIL observation publishers and one relay-status subscription; nothing else."""

    def __init__(self, context, vehicle_domain):
        self._booting = True
        super().__init__(SINK_NODE, context=context, enable_rosout=False, start_parameter_services=False,
                         use_global_arguments=False)
        self._booting = False
        if self._parameter_event_publisher:
            self.destroy_publisher(self._parameter_event_publisher)
            self._parameter_event_publisher = None
        self.vehicle_domain = vehicle_domain
        self.relay, self.relay_receipt = None, -float('inf')
        self.outputs = {source: self.create_publisher(String, topic, srm_qos()) for source, topic in TOPICS.items()}
        from .vehicle_context_relay import qos
        self.create_subscription(String, V.RELAY_STATUS, self.on_relay, qos(True))

    def create_publisher(self, kind, topic, *args, **kwargs):
        if self._booting and topic == '/parameter_events' or kind is String and topic in TOPICS.values():
            return super().create_publisher(kind, topic, *args, **kwargs)
        raise PermissionError('Bench sink can publish only the two HIL observation topics')

    def create_subscription(self, kind, topic, *args, **kwargs):
        if kind is not String or topic != V.RELAY_STATUS:
            raise PermissionError('Bench sink subscribes only to the relay status')
        return super().create_subscription(kind, topic, *args, **kwargs)

    def create_client(self, *_args, **_kwargs):
        raise PermissionError('Bench sink has no service clients')

    def create_service(self, *_args, **_kwargs):
        raise PermissionError('Bench sink has no service servers')

    def on_relay(self, msg):
        try:
            self.relay = json.loads(msg.data)
        except ValueError:
            self.relay = {'ok': False, 'error': 'malformed relay status'}
        self.relay_receipt = time.monotonic()

    def check(self, coordinator_status=None):
        if list(self.clients) or list(self.services) or len(list(self.subscriptions)) != 1:
            return 'Bench sink has unexpected endpoints'
        nodes = [name for name, _ in self.get_node_names_and_namespaces()]
        for name in ('emergency_yield', 'emergency_yield_supervisor'):
            if nodes.count(name) != 1:
                return f'Exactly one {name} is required in the bench replica domain (found {nodes.count(name)})'
        hardware = sorted(n for n in nodes if HARDWARE.search(n))
        if hardware:
            return 'Vehicle/radio interfaces prohibited on the bench: ' + ', '.join(hardware)
        if any(name == GATE_SERVICE for name, _ in self.get_service_names_and_types()):
            return 'A vehicle_cmd_gate set_stop service exists in the replica domain'
        if not isinstance(coordinator_status, dict) or coordinator_status.get('deployment_profile') != 'hil_stop_only':
            return 'The coordinator must report deployment_profile hil_stop_only'
        for topic in TOPICS.values():
            pubs = self.get_publishers_info_by_topic(topic)
            if len(pubs) != 1 or pubs[0].node_name != self.get_name() or pubs[0].topic_type != 'std_msgs/msg/String':
                return 'Competing or wrong-type HIL observation publisher: ' + topic
            subs = self.get_subscriptions_info_by_topic(topic)
            if not any(s.node_name == 'emergency_yield' and s.topic_type == 'std_msgs/msg/String' for s in subs):
                return 'The coordinator must subscribe to the HIL input: ' + topic
        for topic in V.OPERATIONAL_OBSERVATIONS:
            if self.get_publishers_info_by_topic(topic):
                return 'Operational observation publisher prohibited: ' + topic
        relay = self.relay or {}
        if time.monotonic() - self.relay_receipt > RELAY_STALE_S or relay.get('ok') is not True \
                or relay.get('vehicle_domain') != self.vehicle_domain \
                or relay.get('replica_domain') != self.context.get_domain_id():
            return 'S2 relay status missing, stale, not ok or for other domains'
        return ''


class BenchDelivery(SimulatorDelivery):
    """simulation-validation generator topics -> the coordinator's HIL inputs in the bench replica domain."""

    def __init__(self, backend, context, station, vehicle_domain):
        validate_environment(vehicle_domain, context.get_domain_id(), backend.context.get_domain_id())
        if backend.profile.mode != 'simulation-validation' or backend.delivery.fault != 'none':
            raise ValueError('Stop-bridge bench delivery requires simulation-validation and fault_profile=none')
        params = backend.configuration.p
        if params.get('deployment_profile') != 'hil_stop_only':
            raise ValueError('Stop-bridge bench delivery requires the generated hil_stop_only bench parameters')
        if params.get('bsm_topic') != TOPICS['bsm'] or params.get('srm_topic') != TOPICS['srm']:
            raise ValueError('Bench parameters must name the HIL observation topics')
        self.backend, self.station = backend, station_id(station)
        if self.station not in params['monitored_station_ids']:
            raise ValueError('Bench parameters must permit the bound reserved station')
        self.vehicle_domain = vehicle_domain
        self.sink = BenchSink(context, vehicle_domain)
        self.sent, self.rejected = dict(srm=0, bsm=0), 0
        self.error, self.checked = 'Waiting for bench replica discovery', -float('inf')
        from .simulator_delivery import SOURCES
        for source, topic in SOURCES.items():
            backend.create_subscription(String, topic, lambda msg, s=source: self.receive(s, msg),
                                        srm_qos(), callback_group=backend.cb)

    def check(self):
        now = time.monotonic()
        if now - self.checked < .2:
            return self.error
        _, _, observed, receipts, _ = self.backend.ingress.snapshot()
        status = observed.get('algorithm') if now - receipts.get('algorithm', -float('inf')) < 1.5 else None
        error = self.sink.check(status)
        if not error and now - receipts.get('heartbeat', -float('inf')) > 1.:
            error = 'Coordinator heartbeat is unavailable or stale'
        from .simulator_delivery import SOURCES
        for topic in SOURCES.values():
            pubs = self.backend.get_publishers_info_by_topic(topic)
            if len(pubs) != 1 or pubs[0].node_name != self.backend.get_name():
                error = 'Source must have exactly the existing backend publisher: ' + topic
        self.error, self.checked = error, now
        return error

    def report(self):
        relay = self.sink.relay or {}
        return dict(profile='stop-bridge-bench', bench_only=True, label=LABEL, station_id=self.station,
                    vehicle_domain=self.vehicle_domain, replica_domain=self.sink.context.get_domain_id(),
                    topics=TOPICS, sent=dict(self.sent), rejected=self.rejected, error=self.error,
                    relay_ok=bool(relay.get('ok')), relay_gate_trusted=relay.get('gate_trusted'))
