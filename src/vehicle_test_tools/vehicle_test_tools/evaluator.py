"""Independent ROS-only shadow evaluator. No generator import or direct message API.

The executable owns one shadow-domain ROS context and never joins the live domain.
Live map/route/projector/odometry arrive as serialized copies on fixed test topics.
"""
import argparse
import json
import os
import time

from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from .backend import Ingress, LATCHED
from .configuration import AlgorithmConfiguration
from .model import ACTIVE, diagnostic_json
from .shadow import ShadowAlgorithm
from . import policy as P
from .delivery import OperatingProfile, MODES

# Production EV_INPUT_QUEUE_DEPTH=20, BEST_EFFORT, VOLATILE, KEEP_LAST.
OBSERVATION_QOS = QoSProfile(depth=20, reliability=ReliabilityPolicy.BEST_EFFORT)


class Evaluator(Ingress):
    def __init__(self, context, configuration=None, mode='shadow'):
        self.profile = OperatingProfile(mode)
        self.profile.require_enabled()
        super().__init__(context, shadow=True)
        self.configuration = configuration or AlgorithmConfiguration()
        self.algorithm, self.session, self.started_utc = None, None, None
        self.generator_receipt, self.generator_active = -float('inf'), False
        self.last_algorithm, self.failure = {}, ''
        self.generator_error = ''
        self.output = self.create_publisher(String, P.EVALUATION, LATCHED)
        self.create_subscription(String, P.STATUS, self.on_generator_status, LATCHED)
        self.create_subscription(String, self.profile.srm, self.on_srm, OBSERVATION_QOS)
        self.create_subscription(String, self.profile.bsm, self.on_bsm, OBSERVATION_QOS)
        self.create_timer(self.configuration.period, self.update)

    def create_publisher(self, kind, topic, *args, **kwargs):
        if topic == P.EVALUATION:
            return Node.create_publisher(self, kind, topic, *args, **kwargs)
        return super().create_publisher(kind, topic, *args, **kwargs)

    def create_subscription(self, kind, topic, *args, **kwargs):
        if topic in (P.STATUS, P.SRM, P.BSM, P.SIM_SRM, P.SIM_BSM):
            return Node.create_subscription(self, kind, topic, *args, **kwargs)
        return super().create_subscription(kind, topic, *args, **kwargs)

    def on_generator_status(self, msg):
        status = json.loads(msg.data)
        self.generator_receipt = time.monotonic()
        self.generator_error = ''
        if (status.get('mode') != self.profile.mode
                or status.get('configuration') != self.configuration.report()):
            self.generator_error = 'Generator operating profile or configuration differs'
            self.generator_active = False
            self.algorithm, self.last_algorithm = None, {}
            return
        active = status.get('state') in ACTIVE
        session = status.get('session')
        if active and session and (session != self.session or self.algorithm is None):
            self.session, self.started_utc = session, status['started_utc']
            self.algorithm = ShadowAlgorithm(self.configuration)
            self.last_algorithm = {}
        if not active:
            self.algorithm, self.last_algorithm = None, {}
        self.generator_active = active

    def isolation_error(self):
        error = P.graph_error([n for n, _ in self.get_node_names_and_namespaces()],
                              [t for t, _ in self.get_topic_names_and_types()])
        if list(self.clients) or list(self.services):
            return 'Evaluator unexpectedly has service endpoints'
        return error

    def on_srm(self, msg):
        self.receive('srm', msg)

    def on_bsm(self, msg):
        self.receive('bsm', msg)

    def receive(self, source, msg):
        if not self.generator_active or self.algorithm is None:
            return
        now = time.monotonic()
        try:
            if now-self.generator_receipt > 1.:
                raise ValueError('Generator status is stale')
            if self.isolation_error():
                raise ValueError('Shadow isolation failed')
            if self.ego is None or self.world is None:
                raise ValueError('Live context unavailable')
            self.ego.validate(now)
            self.algorithm.ingest_text(source, msg.data, self.world, now, time.time())
        except ValueError as exc:
            self.failure = str(exc)

    def update(self):
        now = time.monotonic()
        ready, error = False, self.isolation_error()
        try:
            if error:
                raise ValueError(error)
            if self.generator_error:
                raise ValueError(self.generator_error)
            if self.ego is None or self.world is None:
                raise ValueError(self.error or 'Awaiting live map/projector/route/odometry copies')
            self.ego.validate(now)
            self.world.route(0.)
            ready = True
            if self.algorithm and self.generator_active:
                if now-self.generator_receipt > 1.:
                    raise ValueError('Generator status is stale')
                self.last_algorithm = self.algorithm.step(self.world, self.ego, now, time.time())
                self.last_algorithm['session'] = self.session
            self.failure = ''
        except Exception as exc:
            error = str(exc)
            self.algorithm, self.last_algorithm = None, {}
            ready = False
        state = dict(ready=ready, error=error or self.failure, session=self.session,
                     configuration=self.configuration.report(), algorithm=self.last_algorithm,
                     execute_actions=False, message_path='ROS subscriptions only',
                     node=self.get_name(), pid=os.getpid(), mode=self.profile.mode)
        self.output.publish(String(data=json.dumps(diagnostic_json(state), allow_nan=False)))


def arguments(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--live-domain', type=int, default=0)
    parser.add_argument('--shadow-domain', type=int, default=191)
    parser.add_argument('--mode', choices=MODES, default='shadow')
    parser.add_argument('--params-file')
    parser.add_argument('--config-node', default='/emergency_yield')
    parser.add_argument('--allow-test-stations', action='store_true')
    options = parser.parse_args(argv)
    OperatingProfile(options.mode).require_enabled()
    P.domains(options.live_domain, options.shadow_domain, options.mode)
    return options


def main(argv=None):
    options = arguments(argv)
    config = AlgorithmConfiguration(options.params_file, options.config_node, options.allow_test_stations)
    os.environ['ROS_LOCALHOST_ONLY'] = '1'
    os.environ.pop('CYCLONEDDS_URI', None)
    context = Context()
    context.init(args=[], domain_id=options.shadow_domain)
    node = Evaluator(context, config, options.mode)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if context.ok():
            context.shutdown()
