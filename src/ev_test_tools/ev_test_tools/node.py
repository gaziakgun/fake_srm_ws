"""SIM ONLY. ev_test_runner: the backend of the RViz test panel and the PyQt client.

Services (std_srvs/Trigger) under /ev_test/:
  start_sim, start_sim_adapi, start_yield, start_generator, reset, engage,
  run_a, run_b, run_c, run_d1, run_d2, run_e, run_f1, run_f2, run_g, run_all, stop,
  confirm_resume, release_yield, operator_release, watchdog_recovery (the client asks
  "Scene clear?" first), shutdown (everything it started except the sim), shutdown_all
  (MANUAL_RUN section 6), kill_leftovers.
Topics (std_msgs/String JSON, transient_local):
  /ev_test/status     4 Hz: lock, ready, button enables, indicator groups, running scenario,
                      step, PASS/FAIL, log tail
  /ev_test/scenarios  once: labels, MANUAL_RUN.md sections, Run all order
The node runs independently of RViz (restart RViz any time)."""
import json
import os
import time

import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger

from . import commands as C
from . import indicators as I
from .monitor import Monitor, brief
from .runner import RUN_ALL, RUN_DIR, Runner

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def scenarios_payload():
    return dict(order=list(C.SCENARIOS), run_all=list(RUN_ALL),
                scenarios={k: dict(label=v[0], section=C.doc_section(v[1])) for k, v in C.SCENARIOS.items()})


class EvTestRunner:
    def __init__(self):
        self.node = rclpy.create_node('ev_test_runner')
        self.monitor = Monitor(self.node)
        self.runner = Runner(self.monitor, log_path=os.path.join(RUN_DIR, 'runner.log'))
        self.status_pub = self.node.create_publisher(String, '/ev_test/status', LATCHED)
        self.scen_pub = self.node.create_publisher(String, '/ev_test/scenarios', LATCHED)
        self.scen_pub.publish(String(data=json.dumps(scenarios_payload())))
        r = self.runner
        actions = {
            'start_sim': lambda: self._start_sim(False), 'start_sim_adapi': lambda: self._start_sim(True),
            'start_yield': lambda: r.request('start_yield'), 'start_generator': lambda: r.request('start_generator'),
            'reset': lambda: r.request('reset'), 'engage': lambda: r.request('engage'),
            'run_all': r.request_run_all, 'stop': r.request_stop,
            'confirm_resume': lambda: r.request('confirm_resume', scenario_ok=True),
            'release_yield': lambda: r.request('release_yield', scenario_ok=True),
            'operator_release': lambda: r.request('operator_release', scenario_ok=True),
            'watchdog_recovery': lambda: r.request('watchdog_recovery', scenario_ok=True),
            'shutdown': lambda: r.request_shutdown(False), 'shutdown_all': lambda: r.request_shutdown(True),
            'kill_leftovers': lambda: r.request('kill_leftovers'),
        }
        for k in C.SCENARIOS:
            actions['run_' + k] = (lambda key=k: r.request_scenario(key))
        self.services = [self.node.create_service(Trigger, '/ev_test/' + name, self._handler(name, fn))
                         for name, fn in actions.items()]
        self.node.create_timer(0.25, self.publish_status)
        missing = C.check_against_doc()
        r.log('ev_test_runner started; commands verified against MANUAL_RUN.md' if not missing else
              'WARNING: commands not found verbatim in MANUAL_RUN.md:\n  ' + '\n  '.join(missing))

    def _start_sim(self, overlay):
        self.runner.adapi_overlay = overlay
        return self.runner.request('start_sim')

    def _handler(self, name, fn):
        def cb(request, response):
            try:
                response.success, response.message = fn()
            except Exception as exc:
                response.success, response.message = False, str(exc)
            self.runner.log(f'service {name}: {"accepted" if response.success else "refused"}: {response.message}')
            return response
        return cb

    def status_dict(self):
        s = self.monitor.snapshot()
        r = self.runner
        sc = r.scenario if (r.busy or '').startswith('scenario') else None
        ind = I.build(s, sc)
        return dict(stamp=time.time(), pid=os.getpid(), lock=dict(ok=s['lock'][0], reason=s['lock'][1]),
                    ready=I.ready(s), enabled=I.enabled(s, r.busy, r.run_all), indicators=ind['groups'],
                    big=ind['big'], plot=ind['plot'], brief=brief(s), runner=r.status())

    def publish_status(self):
        try:
            self.status_pub.publish(String(data=json.dumps(self.status_dict(), default=str)))
        except Exception as exc:     # never let a status bug kill the backend
            self.node.get_logger().error(f'status not published: {exc}')


def main():
    rclpy.init()
    backend = EvTestRunner()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(backend.node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        backend.runner.request_stop()
        try:
            backend.node.destroy_node()
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()
