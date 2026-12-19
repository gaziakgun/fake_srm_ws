"""Bench-only stand-in for the coordinator as a stop WRITER (test_stop_bridge_bench.py). Not a coordinator.

Runs in the isolated REPLICA domain as node ``emergency_yield`` and uses the installed, unchanged
cuip_v2x_emergency_yield ``AutowareAdapter`` (the class the coordinator uses for set_stop: the same 1 s
response and ownership deadlines, F5 retry policy, ownership evidence from is_stopped and latched faults)
with the real ``ActionAuthority('hil_stop_only', True)``. It publishes the coordinator's status fields that
the bridge reads (deployment_profile, execute_actions, action_authority) and a heartbeat for the real
watchdog supervisor. It never decides anything: the bench test commands it over stdin (JSON lines).

  {"cmd": "want", "stop": true|false|null}   adapter.request(stop) every tick while set (operator release
                                              = want false, after the test confirmed the scene)
  {"cmd": "mode", "mode": "<heartbeat mode>"}
  {"cmd": "heartbeat", "on": true|false}
  {"cmd": "raw", "stop": bool, "source": str} one direct call on the adapter's own client (same endpoint)
  {"cmd": "burst", "n": int, "period": s, "out": path}  n raw calls, alternating stop, one in flight
"""
import argparse
import json
import os
import sys
import threading
import time

import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from tier4_control_msgs.msg import IsStopped
from tier4_control_msgs.srv import SetStop

from cuip_v2x_emergency_yield.action_authority import ActionAuthority
from cuip_v2x_emergency_yield.autoware_adapter import AutowareAdapter
from cuip_v2x_emergency_yield.heartbeat import encode
from cuip_v2x_emergency_yield.yield_supervisor import trusted_endpoint

SOURCE = 'cuip_v2x_emergency_yield'
GATE_STATE = '/control/vehicle_cmd_gate/is_stopped'


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--service', required=True)
    o = parser.parse_args()
    domain = int(os.environ.get('ROS_DOMAIN_ID', '0'))
    if not 128 <= domain <= 232 or os.environ.get('ROS_LOCALHOST_ONLY') != '1' or os.environ.get('CYCLONEDDS_URI'):
        raise SystemExit('writer double: isolated replica test domain only')
    rclpy.init(args=[])
    node = Node('emergency_yield', enable_rosout=False)
    authority = ActionAuthority('hil_stop_only', True)
    adapter = AutowareAdapter(node, o.service, SOURCE, authority=authority)
    latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    status_pub = node.create_publisher(String, '/v2x/emergency_yield/status', latched)
    heartbeat_pub = node.create_publisher(String, '/v2x/emergency_yield/heartbeat', 10)
    state = dict(want=None, mode='idle', heartbeat=True, seq=0, raw=[], gate_rx=[])
    lock = threading.Lock()

    def on_gate(msg):
        # The coordinator's rule (state_endpoint): only the single trusted publisher is evidence.
        gid = trusted_endpoint(node.get_publishers_info_by_topic(GATE_STATE), ReliabilityPolicy.RELIABLE,
                               DurabilityPolicy.TRANSIENT_LOCAL)
        if gid is None:
            adapter.invalidate_status()
            return
        adapter.observe(msg)
        with lock:
            state['gate_rx'].append((round(time.monotonic(), 4), list(msg.requested_sources)))
            del state['gate_rx'][:-20]

    node.create_subscription(IsStopped, GATE_STATE, on_gate, latched)

    def raw_call(stop, source):
        request = SetStop.Request()
        request.stop, request.request_source = stop, source
        t0 = time.monotonic()
        future = adapter.client.call_async(request)
        record = dict(stop=stop, source=source, t=round(t0, 4), result=None, latency_s=None)

        def done(f):
            try:
                r = f.result()
                record.update(result=dict(success=r.status.success, message=r.status.message),
                              latency_s=round(time.monotonic() - t0, 5))
            except Exception as exc:  # noqa: BLE001
                record.update(result=dict(error=str(exc)))
        future.add_done_callback(done)
        with lock:
            state['raw'].append(record)
            del state['raw'][:-20]
        return future, record

    def burst(n, period, out):
        records = []
        for i in range(n):
            t0 = time.monotonic()
            future, record = raw_call(i % 2 == 0, SOURCE)
            while not future.done() and time.monotonic() - t0 < 3.:
                time.sleep(.0005)
            records.append(record)
            rest = period - (time.monotonic() - t0)
            if rest > 0:
                time.sleep(rest)
        with open(out + '.tmp', 'w', encoding='utf-8') as f:
            json.dump(records, f)
        os.replace(out + '.tmp', out)      # the test waits for the final name: never a partial file

    def tick():
        with lock:
            want, mode, beat = state['want'], state['mode'], state['heartbeat']
        if want is not None:
            adapter.request(want)
        adapter.poll()
        if beat:
            state['seq'] += 1
            heartbeat_pub.publish(String(data=encode(state['seq'], mode, own_stop=adapter.hold_confirmed,
                                                     watchdog_stop_adopted=False, pid=os.getpid())))
        with lock:
            status = dict(writer_double=True, deployment_profile=authority.profile, execute_actions=True,
                          execution_mode=authority.execution_mode, action_authority=authority.as_dict(),
                          want=want, mode=mode, heartbeat=beat, hold_confirmed=adapter.hold_confirmed,
                          released=adapter.released, own_stop_observed=adapter.own_hold,
                          other_sources=adapter.other_sources, outcome_unknown=adapter.outcome_unknown,
                          faults=adapter.faults, error=adapter.error, stop_acknowledgment=adapter.ack_status(),
                          late_responses=list(adapter.late_responses), raw=list(state['raw']),
                          gate_rx=list(state['gate_rx']), dispatch_count=adapter.dispatch_count,
                          wall_time=time.time())
        status_pub.publish(String(data=json.dumps(status, default=str)))

    node.create_timer(.1, tick)
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()
    print('writer double ready', flush=True)
    for line in sys.stdin:
        c = json.loads(line)
        with lock:
            if c['cmd'] == 'want':
                state['want'] = c['stop']
            elif c['cmd'] == 'mode':
                state['mode'] = c['mode']
            elif c['cmd'] == 'heartbeat':
                state['heartbeat'] = c['on']
        if c['cmd'] == 'raw':
            raw_call(c['stop'], c['source'])
        elif c['cmd'] == 'burst':
            threading.Thread(target=burst, args=(c['n'], c['period'], c['out']), daemon=True).start()
    executor.shutdown()
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
