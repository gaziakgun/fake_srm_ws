"""Fixed two-topic simulator transport; no ego commands or vehicle adapter.

Reuse the existing backend's source-side node so the shadow evaluator and shadow
graph allowlist stay unchanged. Only the separate sink joins the simulator domain.
"""
import os
import re
import time

from rclpy.node import Node
from std_msgs.msg import String
from fake_srm_generator.srm_builder import srm_qos
from cuip_v2x_emergency_yield.srm_adapter import read_srm
from cuip_v2x_emergency_yield.bsm_adapter import read_bsm
from . import policy as P

TOPICS = {'srm': P.ROOT+'/integration/observations/srm',
          'bsm': P.ROOT+'/integration/observations/bsm'}
SOURCES = {'srm': P.SIM_SRM, 'bsm': P.SIM_BSM}
DEFAULT_STATION = 0xf0000001
HARDWARE = re.compile(r'(pacmod|pacifica_interface|ssc_interface|socketcan|can_receiver|can_sender|'
                      r'vehicle_interface|v2x_radio|v2x_receiver|dsrc|obu)', re.I)


def station_id(value):
    try:
        number = int(value, 0) if isinstance(value, str) else value
    except (ValueError, TypeError) as exc:
        raise ValueError('Station ID must be an integer') from exc
    if type(number) is not int or not 0xf0000000 <= number <= 0xffffffff:
        raise ValueError('Station ID must be in reserved range 0xF0000000..0xFFFFFFFF')
    return number


def validate_domains(live, shadow):
    P.domains(live, shadow, 'simulation-validation')
    if live < 128 or shadow < 128:
        raise ValueError('Simulator delivery requires two reserved test domains in [128,232]')
    if os.getenv('ROS_LOCALHOST_ONLY') != '1' or os.getenv('CYCLONEDDS_URI'):
        raise PermissionError('Simulator delivery requires localhost DDS without a custom transport configuration')


class SimulatorSink(Node):
    """Only two observation publishers; no parameter endpoints or control clients."""
    def __init__(self, context):
        self._booting = True
        super().__init__('vehicle_test_simulator_delivery', context=context,
                         enable_rosout=False, start_parameter_services=False, use_global_arguments=False)
        self._booting = False
        if self._parameter_event_publisher:
            self.destroy_publisher(self._parameter_event_publisher)
            self._parameter_event_publisher = None
        self.outputs = {source: self.create_publisher(String, topic, srm_qos())
                        for source, topic in TOPICS.items()}

    def create_publisher(self, kind, topic, *args, **kwargs):
        if self._booting and topic == '/parameter_events' or kind is String and topic in TOPICS.values():
            return super().create_publisher(kind, topic, *args, **kwargs)
        raise PermissionError('Simulator sink can publish only fixed SRM/BSM observation topics')

    def create_client(self, *_args, **_kwargs):
        raise PermissionError('Simulator sink has no service clients')

    def create_service(self, *_args, **_kwargs):
        raise PermissionError('Simulator sink has no service servers')

    def check(self):
        nodes = [name for name, _ in self.get_node_names_and_namespaces()]
        if nodes.count('simple_planning_simulator') != 1:
            return 'Exactly one simple_planning_simulator is required on the delivery domain'
        if nodes.count('emergency_yield') != 1:
            return 'Exactly one independently running emergency_yield node is required'
        hardware = sorted(n for n in nodes if HARDWARE.search(n))
        if hardware:
            return 'Vehicle/radio interfaces prohibited in simulator delivery: '+', '.join(hardware)
        if not any(p.node_name == 'simple_planning_simulator' and p.topic_type == 'nav_msgs/msg/Odometry'
                   for topic in ('/localization/kinematic_state', '/simulation/debug/localization/kinematic_state')
                   for p in self.get_publishers_info_by_topic(topic)):
            return 'Planning simulator must supply the simulated odometry interface'
        if list(self.clients) or list(self.services) or list(self.subscriptions):
            return 'Simulator sink has unexpected inbound/service endpoints'
        for topic in TOPICS.values():
            pubs = self.get_publishers_info_by_topic(topic)
            if len(pubs) != 1 or any(p.node_name != self.get_name() or p.topic_type != 'std_msgs/msg/String' for p in pubs):
                return 'Competing or wrong-type observation publisher: '+topic
            subs = self.get_subscriptions_info_by_topic(topic)
            if not any(s.node_name == 'emergency_yield' and s.topic_type == 'std_msgs/msg/String' for s in subs):
                return 'Existing yield node must subscribe to the dedicated input: '+topic
        for topic in ('/v2x/srm', '/v2x/bsm'):
            if self.get_publishers_info_by_topic(topic):
                return 'External/legacy observation publisher prohibited: '+topic
        return ''


class SimulatorDelivery:
    """Forward exact wire payloads only while this generator session is active."""
    def __init__(self, backend, context, station):
        validate_domains(context.get_domain_id(), backend.context.get_domain_id())
        if backend.profile.mode != 'simulation-validation' or backend.delivery.fault != 'none':
            raise ValueError('Simulator delivery requires simulation-validation and fault_profile=none')
        self.backend, self.station = backend, station_id(station)
        self.sink = SimulatorSink(context)
        self.sent = dict(srm=0, bsm=0)
        self.rejected = 0
        self.error = 'Waiting for simulator and yield-node discovery'
        for source, topic in SOURCES.items():
            backend.create_subscription(String, topic, lambda msg, s=source: self.receive(s, msg),
                                        srm_qos(), callback_group=backend.cb)

    def check(self):
        self.error = self.sink.check()
        _, _, _, receipts, _ = self.backend.ingress.snapshot()
        if time.monotonic()-receipts.get('heartbeat', -float('inf')) > 1.:
            self.error = self.error or 'Independent yield-node heartbeat is unavailable or stale'
        for topic in SOURCES.values():
            pubs = self.backend.get_publishers_info_by_topic(topic)
            if len(pubs) != 1 or pubs[0].node_name != self.backend.get_name():
                self.error = 'Source must have exactly the existing backend publisher: '+topic
        return self.error

    def receive(self, source, msg):
        b = self.backend
        with b.lock:
            if b.engine.state not in ('STARTING', 'RUNNING') or not b.started_utc or b.shutting_down:
                return
            if self.check() or b.engine.isolation_error:
                return
            now = time.time()
            try:
                obs = (read_srm(msg.data, now, monitored=[self.station], prefer_j2735=True)
                       if source == 'srm' else read_bsm(msg.data, now, [self.station]))
                # Reject old sessions and queued/replayed observations without editing
                # station identity, source timestamps, JSON formatting or payload bytes.
                if obs.source_timestamp is None or not b.started_utc-.002 <= obs.source_timestamp <= now+.2:
                    raise ValueError('Observation does not belong to current session')
                if now-obs.source_timestamp > 1.:
                    raise ValueError('Observation is stale')
            except (ValueError, TypeError, KeyError, OverflowError):
                self.rejected += 1
                return
            self.sink.outputs[source].publish(msg)
            self.sent[source] += 1

    def report(self):
        return dict(profile='simulator-integration', simulator_only=True, station_id=self.station,
                    topics=TOPICS, sent=dict(self.sent), rejected=self.rejected, error=self.error)
