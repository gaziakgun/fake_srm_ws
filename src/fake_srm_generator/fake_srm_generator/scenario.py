"""Scenario motion and network model for the fake SRM generator (ROS-free).

Scenarios (goal field ``scenario``):
- behind (default) / parallel: the ambulance starts ``initial_gap_m`` behind the
  ego on the path and drives forward (parallel: with a large lateral offset);
- ahead: starts ``initial_gap_m`` ahead and drives forward; optionally stops at
  ``stop_at_s`` for ``stop_duration_s`` (red light), then drives on;
- oncoming: starts ``initial_gap_m`` ahead and drives backwards along the path,
  i.e. toward the ego (lateral_offset_m > 0: opposite lane; 0: wrong-way in the
  ego's lane);
- path: drives along an explicit lanelet sequence;
- parked: stands ``initial_gap_m`` ahead of the ego (Move Over scenes); optionally
  starts moving after ``restart_after_s`` or when the ego comes within
  ``restart_within_m`` (``start``), accelerating at ``restart_accel_mps2``.

The network model delays each SRM by a sampled latency (normal, truncated at 0),
drops a fraction, and stamps the source time with wall-clock UTC + clock skew at
generation. Publication order follows the delayed release times, so jitter
larger than the period reorders messages.
"""
import heapq
import math
import random


class Motion:
    def __init__(self, scenario, start_s, speed, stop_at_s=0., stop_duration_s=0., restart_after_s=0.,
                 restart_accel_mps2=0.):
        self.scenario = scenario or 'behind'
        self.s = start_s
        self.s0 = start_s
        self.speed = speed
        self.direction = -1. if self.scenario == 'oncoming' else 1.
        self.stop_at, self.stop_for = stop_at_s, stop_duration_s
        self.t = 0.
        self.restart_after = restart_after_s
        self.accel = restart_accel_mps2 or 2.
        self.started = None        # parked: time it started moving

    def start(self):
        """parked: start moving now (idempotent)."""
        if self.started is None:
            self.started = self.t

    def current_speed(self):
        if self.scenario == 'parked':
            if self.started is None and self.restart_after > 0 and self.t >= self.restart_after:
                self.started = self.restart_after
            if self.started is None:
                return 0.
            return min(self.speed, self.accel*(self.t-self.started))
        if self.scenario == 'ahead' and self.stop_at > 0 and self.stop_at <= self.t < self.stop_at+self.stop_for:
            return 0.
        return self.speed

    def step(self, dt):
        v = self.current_speed()
        self.s += self.direction*v*dt
        self.t += dt
        return self.s, v


class Network:
    def __init__(self, latency_mean_s=0., latency_jitter_s=0., drop_rate=0., seed=0):
        self.mean, self.jitter, self.drop = latency_mean_s, latency_jitter_s, drop_rate
        self.rng = random.Random(seed or None)
        self.queue = []
        self.count = 0
        self.dropped = 0

    @property
    def active(self):
        return self.mean > 0 or self.jitter > 0 or self.drop > 0

    def submit(self, now, item):
        self.count += 1
        if self.drop > 0 and self.rng.random() < self.drop:
            self.dropped += 1
            return
        delay = max(0., self.rng.gauss(self.mean, self.jitter)) if self.jitter > 0 else max(0., self.mean)
        heapq.heappush(self.queue, (now+delay, self.count, item))

    def due(self, now):
        out = []
        while self.queue and self.queue[0][0] <= now:
            out.append(heapq.heappop(self.queue)[2])
        return out

    def next_release(self):
        return self.queue[0][0] if self.queue else math.inf
