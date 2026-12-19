"""Synthetic SRM/BSM -> the independently launched SHADOW coordinator, replica domain only.

Same exact-payload forwarding rules as the simulator delivery (session binding, reserved
station, stale/replay rejection, no re-encoding), inherited unchanged from
SimulatorDelivery.receive. Only the target and its fail-closed checks differ: the target
is the localhost replica domain of vehicle_shadow.py, never the vehicle's domain, and every
forwarded message requires a verified replica graph, a passive SHADOW coordinator and a
healthy one-way context relay.
"""
import json
import os
import time

from rclpy.node import Node
from std_msgs.msg import String
from fake_srm_generator.srm_builder import srm_qos

from . import policy as P
from . import vehicle_shadow as V
from .simulator_delivery import SimulatorDelivery
from .vehicle_shadow_record import ShadowRecord

CHECK_PERIOD_S = .2


def validate_environment(vehicle, replica, shadow):
    V.domains(vehicle, replica, shadow)
    if os.getenv('ROS_LOCALHOST_ONLY') != '1' or os.getenv('CYCLONEDDS_URI'):
        raise PermissionError('Vehicle shadow delivery requires localhost DDS without a custom transport configuration')


class VehicleShadowSink(Node):
    """Two fixed observation publishers and one relay-status subscription, nothing else."""
    def __init__(self, context, vehicle_domain):
        self._booting = True
        super().__init__(V.SINK_NODE, context=context, enable_rosout=False,
                         start_parameter_services=False, use_global_arguments=False)
        self._booting = False
        if self._parameter_event_publisher:
            self.destroy_publisher(self._parameter_event_publisher)
            self._parameter_event_publisher = None
        self.vehicle_domain = vehicle_domain
        self.relay, self.relay_receipt = None, -float('inf')
        self.outputs = {source: self.create_publisher(String, topic, srm_qos())
                        for source, topic in V.TARGETS.items()}
        from .vehicle_context_relay import qos
        self.create_subscription(String, V.RELAY_STATUS, self.on_relay, qos(True))

    def create_publisher(self, kind, topic, *args, **kwargs):
        if self._booting and topic == '/parameter_events' or kind is String and topic in V.TARGETS.values():
            return super().create_publisher(kind, topic, *args, **kwargs)
        raise PermissionError('Vehicle shadow sink can publish only the two dedicated observation topics')

    def create_subscription(self, kind, topic, *args, **kwargs):
        if kind is not String or topic != V.RELAY_STATUS:
            raise PermissionError('Vehicle shadow sink subscribes only to the relay status')
        return super().create_subscription(kind, topic, *args, **kwargs)

    def create_client(self, *_args, **_kwargs):
        raise PermissionError('Vehicle shadow sink has no service clients')

    def create_service(self, *_args, **_kwargs):
        raise PermissionError('Vehicle shadow sink has no service servers')

    def on_relay(self, msg):
        try:
            self.relay = json.loads(msg.data)
        except ValueError:
            self.relay = {'ok': False, 'error': 'malformed relay status'}
        self.relay_receipt = time.monotonic()

    def check(self, coordinator_status=None, coordinator_age=None, hypothetical=None):
        if list(self.clients) or list(self.services) or len(list(self.subscriptions)) != 1:
            return 'Vehicle shadow sink has unexpected endpoints'
        error = V.relay_status_error(self.relay, time.monotonic()-self.relay_receipt,
                                     self.vehicle_domain, self.context.get_domain_id())
        return error or V.replica_graph_error(self, coordinator_status, coordinator_age, hypothetical)


class VehicleShadowDelivery(SimulatorDelivery):
    """Shadow-mode generator topics on the shadow domain -> dedicated replica-domain inputs."""
    def __init__(self, backend, context, station, vehicle_domain):
        validate_environment(vehicle_domain, context.get_domain_id(), backend.context.get_domain_id())
        if backend.profile.mode != 'shadow' or backend.delivery.fault != 'none':
            raise ValueError('Vehicle shadow delivery requires the shadow profile and fault_profile=none')
        V.verify_test_input(backend.configuration.path)
        # Whether the verified test input asks the real coordinator for its hypothetical evaluation.
        self.hypothetical = V.hypothetical_requested(backend.configuration.path)
        self.record = ShadowRecord()
        backend.ingress.status_hook = self.record.coordinator
        self.backend, self.station = backend, V.station_id(station)
        if self.station not in backend.configuration.p['monitored_station_ids']:
            raise ValueError('The vehicle shadow test input must permit the bound reserved station')
        self.vehicle_domain = vehicle_domain
        self.sink = VehicleShadowSink(context, vehicle_domain)
        self.sent, self.rejected = dict(srm=0, bsm=0), 0
        self.error, self.checked = 'Waiting for replica discovery', -float('inf')
        for source, topic in {'srm': P.SRM, 'bsm': P.BSM}.items():
            backend.create_subscription(String, topic, lambda msg, s=source: self.receive(s, msg),
                                        srm_qos(), callback_group=backend.cb)

    def check(self):
        now = time.monotonic()
        if now-self.checked < CHECK_PERIOD_S:
            return self.error
        _, _, observed, receipts, _ = self.backend.ingress.snapshot()
        error = self.sink.check(observed.get('algorithm'), now-receipts.get('algorithm', -float('inf')),
                                self.hypothetical)
        if not error and now-receipts.get('heartbeat', -float('inf')) > 1.:
            error = 'Shadow coordinator heartbeat is unavailable or stale'
        for topic in (P.SRM, P.BSM):
            pubs = self.backend.get_publishers_info_by_topic(topic)
            if len(pubs) != 1 or pubs[0].node_name != self.backend.get_name():
                error = 'Source must have exactly the existing backend publisher: '+topic
        self.error, self.checked = error, now
        return error

    def report(self):
        relay = self.sink.relay or {}
        return dict(profile='vehicle-shadow', physical_vehicle_shadow_only=True, station_id=self.station,
                    vehicle_domain=self.vehicle_domain, replica_domain=self.sink.context.get_domain_id(),
                    topics=V.TARGETS, sent=dict(self.sent), rejected=self.rejected, error=self.error,
                    relay_ok=bool(relay.get('ok')), relay_error=relay.get('error'),
                    relay_topics=relay.get('topics'), relay_gate_trust=relay.get('gate_trust'),
                    hypothetical_evaluation_requested=self.hypothetical,
                    record=self.record.report())
