"""Per-scenario records for the physical-vehicle SHADOW test (2026-12-11). Files only; no ROS.

In each scenario's existing log directory (``<log_root>/<scenario>/``, next to the engine's
samples.jsonl) three separate files keep the two sources apart:

Every line carries ``utc``, ``mono_s``, ``scenario_elapsed_s``, ``after_scenario_end`` and the
scenario identifiers ``scenario_id`` (log directory name), ``session``, ``scenario`` and
``station_id``.

* ``real_coordinator_status.jsonl``: the COMPLETE status message of the REAL shadow coordinator
  in the replica domain, timestamped (UTC wall time and backend monotonic time), from the
  scenario start until ``TAIL_S`` after it ends (behaviour after the passage and after
  the synthetic messages stop). Its ``hypothetical_evaluation`` block, when enabled, is
  part of this real-coordinator record.
* ``independent_evaluator.jsonl``: every result of the INDEPENDENT evaluator node (pure
  production classes, hypothetical autonomy) for the same scenario.
* ``comparison.json``: written when the record closes; what each source decided and when.
"""
from datetime import datetime, timezone
import json
import math
import threading
import time
from pathlib import Path

from .model import ACTIVE, diagnostic_json

TAIL_S = 10.
REAL, EVALUATOR = 'real_coordinator_status.jsonl', 'independent_evaluator.jsonl'


def utc_now():
    return datetime.now(timezone.utc).isoformat()


class ShadowRecord:
    def __init__(self, tail_s=TAIL_S):
        self.lock = threading.Lock()
        self.tail_s = tail_s
        self.directory = self.files = self.t0 = self.closing_at = None
        self.ids = {}
        self.counts = {}
        self.summary = None
        self.last_directory = None
        self.reset_summary()

    def reset_summary(self):
        self.track = dict(real=[], hypothetical=[], evaluator=[], real_classes=[], evaluator_classes=[],
                          first=dict(), scenario_end=None)

    # ------------------------------------------------------------ lifecycle
    def poll(self, state, directory, t0, now=None, session=None, scenario=None, station_id=None):
        """Called periodically by the backend: open on a new scenario directory, close after the tail."""
        now = time.monotonic() if now is None else now
        with self.lock:
            if directory and state in ACTIVE and directory != self.directory:
                self._close()
                self._open(directory, t0)
                self.ids = dict(scenario_id=Path(directory).name, session=session, scenario=scenario,
                                station_id=station_id)
            if self.files is not None and state not in ACTIVE:
                if self.closing_at is None:
                    self.closing_at = now + self.tail_s
                    self.track['scenario_end'] = dict(utc=utc_now(), elapsed_s=round(now-self.t0, 3), state=state)
                elif now >= self.closing_at:
                    self._close()

    def _open(self, directory, t0):
        path = Path(directory)
        self.directory, self.t0, self.closing_at = str(path), t0, None
        self.files = {name: (path/name).open('a') for name in (REAL, EVALUATOR)}
        self.counts = {REAL: 0, EVALUATOR: 0}
        self.reset_summary()
        self.last_directory = self.directory

    def _close(self):
        if self.files is None:
            return
        for f in self.files.values():
            f.close()
        self.summary = self.comparison()
        (Path(self.directory)/'comparison.json').write_text(json.dumps(diagnostic_json(self.summary), indent=2,
                                                                       allow_nan=False))
        self.files = self.directory = self.closing_at = None

    def close(self):
        with self.lock:
            self._close()

    # -------------------------------------------------------------- writing
    def _write(self, name, record, now):
        f = self.files[name]
        record = dict(utc=utc_now(), mono_s=round(now, 6), scenario_elapsed_s=round(now-self.t0, 3),
                      after_scenario_end=self.closing_at is not None, **self.ids, **record)
        f.write(json.dumps(diagnostic_json(record), allow_nan=False, default=str) + '\n')
        f.flush()
        self.counts[name] += 1

    def coordinator(self, status, now=None):
        now = time.monotonic() if now is None else now
        with self.lock:
            if self.files is None:
                return
            self._write(REAL, dict(source='real_coordinator', status=status), now)
            elapsed = round(now-self.t0, 3)
            self._note('real', (status.get('state'), status.get('recommended_action')), elapsed)
            for t in (status.get('ev_classifier') or {}).get('tracks') or []:
                self._note('real_classes', t.get('cls'), elapsed)
            h = status.get('hypothetical_evaluation')
            if isinstance(h, dict):
                self._note('hypothetical', (h.get('state'), h.get('recommended_action'),
                                            h.get('hypothetical_decision_eligible')), elapsed)
                if h.get('recommended_action') == 'request_stop':
                    self.track['first'].setdefault('hypothetical_request_stop_s', elapsed)
                if h.get('recommended_action') == 'release_stop':
                    self.track['first'].setdefault('hypothetical_release_stop_s', elapsed)
            if status.get('recommended_action') == 'request_stop':
                self.track['first'].setdefault('real_request_stop_s', elapsed)

    def evaluator(self, result, now=None):
        now = time.monotonic() if now is None else now
        with self.lock:
            if self.files is None:
                return
            self._write(EVALUATOR, dict(source='independent_evaluator', result=result), now)
            elapsed = round(now-self.t0, 3)
            self._note('evaluator', (result.get('coordinator_state'), result.get('shadow_action_intent')), elapsed)
            for t in result.get('tracks') or []:
                self._note('evaluator_classes', t.get('cls'), elapsed)
            if result.get('shadow_action_intent') == 'request_stop':
                self.track['first'].setdefault('evaluator_request_stop_s', elapsed)

    def _note(self, key, value, elapsed):
        seq = self.track[key]
        if value is not None and (not seq or seq[-1]['value'] != value):
            seq.append(dict(elapsed_s=elapsed, value=value))

    # ------------------------------------------------------------ comparison
    def comparison(self):
        t, first = self.track, self.track['first']
        onset = (first.get('hypothetical_request_stop_s'), first.get('evaluator_request_stop_s'))
        return dict(
            directory=self.directory, **self.ids, lines=dict(self.counts), scenario_end=t['scenario_end'],
            sources=dict(real_coordinator=REAL, independent_evaluator=EVALUATOR),
            real_coordinator=dict(state_and_recommendation=t['real'], classes=t['real_classes'],
                                  first_request_stop_s=first.get('real_request_stop_s')),
            real_coordinator_hypothetical=dict(
                state_recommendation_eligibility=t['hypothetical'],
                first_request_stop_s=onset[0], first_release_stop_s=first.get('hypothetical_release_stop_s')),
            independent_evaluator=dict(state_and_intent=t['evaluator'], classes=t['evaluator_classes'],
                                       first_request_stop_s=onset[1]),
            agreement=dict(
                both_recommend_stop=all(v is not None for v in onset),
                request_stop_onset_difference_s=(round(onset[0]-onset[1], 3)
                                                 if all(v is not None for v in onset) else None),
                same_class_sequence=[c['value'] for c in t['real_classes']] ==
                                    [c['value'] for c in t['evaluator_classes']]),
            note=('The real coordinator hypothetical ASSUMES autonomous control, an accepted and held stop and '
                  'resume readiness; its release_stop is not verified physical release safety. The independent '
                  'evaluator assumes no accepted stop and no resume. Compare the request_stop onset and the '
                  'classification, not the later states.'))

    def report(self):
        with self.lock:
            return dict(directory=self.directory or self.last_directory, recording=self.files is not None,
                        lines=dict(self.counts),
                        tail_remaining_s=(round(max(0., self.closing_at-time.monotonic()), 1)
                                          if self.closing_at is not None and math.isfinite(self.closing_at) else None))
