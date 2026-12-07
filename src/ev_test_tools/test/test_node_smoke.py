"""The backend node in an ISOLATED DDS domain (128, localhost only): services exist, the
status and scenario topics are published, and every action is refused by the lock
(no sim, wrong domain). Nothing here can reach the sim on domain 0."""
import json
import os
import time

os.environ['ROS_DOMAIN_ID'] = '128'
os.environ['ROS_LOCALHOST_ONLY'] = '1'
os.environ.pop('CYCLONEDDS_URI', None)

import pytest  # noqa: E402

rclpy = pytest.importorskip('rclpy')
from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from std_msgs.msg import String  # noqa: E402
from std_srvs.srv import Trigger  # noqa: E402

from ev_test_tools.node import EvTestRunner, LATCHED  # noqa: E402


def test_backend_services_status_and_lock():
    rclpy.init()
    try:
        backend = EvTestRunner()
        client = rclpy.create_node('ev_test_smoke_client')
        got = {}
        client.create_subscription(String, '/ev_test/status', lambda m: got.__setitem__('status', m.data), LATCHED)
        client.create_subscription(String, '/ev_test/scenarios', lambda m: got.__setitem__('scen', m.data), LATCHED)
        ex = SingleThreadedExecutor()
        ex.add_node(backend.node)
        ex.add_node(client)
        end = time.time() + 10
        while time.time() < end and not ('scen' in got and 'status' in got and
                                         json.loads(got['status'])['lock']['reason'] != 'starting'):
            ex.spin_once(timeout_sec=0.1)
        status = json.loads(got['status'])
        assert not status['lock']['ok'] and 'ROS_DOMAIN_ID' in status['lock']['reason']
        assert [g['title'] for g in status['indicators']] == ['Ambulance', 'V2X', 'Decision', 'Ego', 'Safety']
        assert not status['enabled']['run_a'] and status['runner']['busy'] is None
        scen = json.loads(got['scen'])
        assert scen['order'] == ['a', 'b', 'c', 'd1', 'd2', 'e', 'f1', 'f2', 'g', 'p1', 'p2', 'p3', 'p4']
        names = {n for n, _ in client.get_service_names_and_types() if n.startswith('/ev_test/')}
        for s in ('run_a', 'run_f1', 'run_p1', 'run_p4', 'run_all', 'stop', 'watchdog_recovery', 'operator_release', 'shutdown',
                  'shutdown_all', 'start_yield', 'start_generator', 'start_sim', 'confirm_resume'):
            assert '/ev_test/' + s in names
        cli = client.create_client(Trigger, '/ev_test/run_a')
        assert cli.wait_for_service(timeout_sec=5)
        fut = cli.call_async(Trigger.Request())
        end = time.time() + 5
        while time.time() < end and not fut.done():
            ex.spin_once(timeout_sec=0.1)
        assert not fut.result().success and 'SAFETY LOCK' in fut.result().message
        backend.node.destroy_node()
        client.destroy_node()
    finally:
        rclpy.shutdown()
