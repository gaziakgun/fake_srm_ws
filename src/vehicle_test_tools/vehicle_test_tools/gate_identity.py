"""Identity of the command gate's is_stopped publisher across the one-way context relay.

H2 stage A, change S2 (2026-12-18). Pure logic: no ROS import, injected clock and publisher hooks.

Why: the replica copy of /control/vehicle_cmd_gate/is_stopped is stop-ownership evidence. The yield
coordinator and supervisor (cuip_v2x_emergency_yield 7bccd21) trust it only from exactly one
RELIABLE + TRANSIENT_LOCAL publisher with a non-zero GID, and treat a change of that publisher as a
new gate session (re-verify, never confirm from the old one). In the replica domain the only
publisher is the context mirror, so a duplicate, replaced or restarted gate in the vehicle domain
would be invisible to those checks. The identity of the REAL gate is therefore checked where it is
visible, in the vehicle domain, by the subscribe-only tap, and the result is reproduced in the
replica domain as publisher lifetime: a new gate session gets a new mirror publisher (replica writers
see a replacement) and loss of trust removes it (replica writers see the publisher disappear).

Tap (GateTap), vehicle domain:
* trusted only while the graph shows exactly one is_stopped publisher with a non-zero GID, the
  IsStopped type and RELIABLE + TRANSIENT_LOCAL QoS (the coordinator's own rule); checked every tap
  loop and again at every received sample;
* each time trust is established a NEW session and a NEW reader generation start, and the caller
  recreates its subscription. Session-S samples are therefore only taken from a reader created after
  the tap saw exactly that one trusted publisher; samples from an older reader (for example queued
  from a publisher that has since vanished) are dropped, never forwarded;
* trust ends on any change of count, GID, type or QoS, on a sample whose receipt-time graph
  disagrees with the session, and on a stall of the tap itself. A new session re-reads the gate's
  latched state through a fresh reader; the tap never re-sends a sample it took earlier.

Mirror (GateMirror), replica domain:
* holds no is_stopped publisher until the tap reports a trusted session; creates a new publisher
  (new GID) for every new session and publishes only that session's samples;
* withdraws the publisher on untrusted tap state, on stale tap gate state, on its own stall and on
  any relay error. A closed session never reopens and nothing is replayed after a withdrawal: only a
  newer tap session restores the gate state.

Residual (F6, OPEN): rclpy on Humble gives no per-message publisher GID, here as in the coordinator.
Attribution at the tap relies on the DDS graph and reader matching being consistent: a reader created
after a publisher has left the graph cannot match it. That narrows the window to the graph/reader
consistency of the DDS implementation; it is not a per-message proof. A gate session change during
an H2 run remains an abort condition.
"""
import math

GATE_TOPIC = '/control/vehicle_cmd_gate/is_stopped'
GATE_TYPE = 'tier4_control_msgs/msg/IsStopped'
STALL_S = 1.0            # a gap in a tap or mirror loop above this ends the gate session
MIRROR_STALE_S = 1.2     # the mirror withdraws without tap gate state for this long
MAX_EVENTS = 1000        # pending gate events in the tap (a blocked writer stalls; it never grows)
RECENT = 5


def endpoint_trust(endpoints, reliable, transient_local):
    """(gid_hex | None, reason, detail) for the is_stopped publishers seen in the vehicle domain.

    ``endpoints``: rclpy TopicEndpointInfo-like objects; ``reliable`` and ``transient_local``: the
    rclpy policy values to compare with. ``gid`` None means untrusted, with ``reason`` saying why."""
    detail = []
    for e in endpoints:
        detail.append(dict(node=e.node_name, namespace=e.node_namespace, type=e.topic_type,
                           gid=bytes(e.endpoint_gid).hex(),
                           reliable=e.qos_profile.reliability == reliable,
                           transient_local=e.qos_profile.durability == transient_local))
    if not detail:
        return None, 'no gate is_stopped publisher in the vehicle domain', detail
    if len(detail) != 1:
        return None, f'{len(detail)} gate is_stopped publishers in the vehicle domain (exactly one required)', detail
    d = detail[0]
    if not any(bytes.fromhex(d['gid'])):
        return None, 'gate is_stopped publisher has a zero GID', detail
    if d['type'] != GATE_TYPE:
        return None, f'gate is_stopped publisher has type {d["type"]}', detail
    if not d['reliable']:
        return None, 'gate is_stopped publisher is not RELIABLE', detail
    if not d['transient_local']:
        return None, 'gate is_stopped publisher is not TRANSIENT_LOCAL', detail
    return d['gid'], '', detail


class GateTap:
    """Vehicle-domain gate trust and session bookkeeping of the tap. Not thread-safe: the caller
    holds its lock. ``events`` is the ordered output for the pipe writer:
    ('state', dict) and ('data', session, payload)."""

    def __init__(self):
        self.session = 0          # last session opened; 0 = none yet
        self.generation = 0       # reader generation; only the current one may deliver samples
        self.trusted = False
        self.gid = None
        self.reason = 'gate not yet evaluated'
        self.publishers = 0
        self.detail = []
        self.events = []
        self.counts = dict(forwarded=0, dropped_old_reader=0, dropped_untrusted=0,
                           dropped_graph_mismatch=0, sessions_closed=0, stalls=0)
        self.closures = []

    def state(self):
        return dict(trusted=self.trusted, session=self.session, gid=self.gid if self.trusted else None,
                    generation=self.generation, reason=self.reason, publishers=self.publishers,
                    detail=list(self.detail), recent_closures=list(self.closures), **self.counts)

    def _emit(self, event):
        if len(self.events) >= MAX_EVENTS:
            raise OverflowError('gate event queue full (pipe writer blocked)')
        self.events.append(event)

    def _close(self, reason):
        self.trusted, self.gid, self.reason = False, None, reason
        self.generation += 1      # every reader of the closed session is now stale
        self.counts['sessions_closed'] += 1
        self.closures = (self.closures + [f'session {self.session}: {reason}'])[-RECENT:]
        self._emit(('state', self.state()))

    def evaluate(self, gid, reason, detail):
        """Apply one graph observation. Returns the reader generation to create a NEW gate
        subscription for, or None when the reader must stay as it is."""
        self.publishers, self.detail = len(detail), list(detail)
        if self.trusted:
            if gid == self.gid:
                return None
            self._close(reason if gid is None else
                        f'gate publisher replaced ({self.gid[:12]}... -> {gid[:12]}...)')
        if gid is None:
            if reason != self.reason:
                self.reason = reason
                self._emit(('state', self.state()))
            return None
        self.session += 1
        self.generation += 1
        self.trusted, self.gid, self.reason = True, gid, ''
        self._emit(('state', self.state()))
        return self.generation

    def receive(self, generation, payload, gid_now):
        """A sample from the reader of ``generation``; ``gid_now`` is the graph's trusted GID at
        receipt (None if untrusted). Returns whether it was forwarded."""
        if generation != self.generation:
            self.counts['dropped_old_reader'] += 1
            return False
        if not self.trusted:
            self.counts['dropped_untrusted'] += 1
            return False
        if gid_now != self.gid:
            self.counts['dropped_graph_mismatch'] += 1
            self._close('gate graph changed at sample receipt')
            return False
        self._emit(('data', self.session, bytes(payload)))
        self.counts['forwarded'] += 1
        return True

    def stall(self, gap_s):
        """The tap could not observe the gate for ``gap_s``: end the session (a new one re-reads
        the latched state through a fresh reader)."""
        if self.trusted:
            self.counts['stalls'] += 1
            self._close(f'tap stalled for {gap_s:.2f} s')
        else:
            self.generation += 1

    def drain(self):
        events, self.events = self.events, []
        return events


class GateMirror:
    """Replica-domain reproduction of the tap's gate sessions as publisher lifetime. Not
    thread-safe: the caller holds its lock. ``create()`` returns a NEW publisher, ``destroy(pub)``
    removes it, ``publish(pub, payload)`` sends serialized bytes."""

    def __init__(self, create, destroy, publish, stale_s=MIRROR_STALE_S, stall_s=STALL_S):
        self.create, self.destroy, self.publish = create, destroy, publish
        self.stale_s, self.stall_s = stale_s, stall_s
        self.publisher = None
        self.session = None       # session the current publisher belongs to
        self.highest = 0          # highest session ever opened here: never reopened
        self.tap, self.tap_receipt = None, -math.inf
        self.last_tick = None
        self.reason = 'no trusted gate session from the vehicle tap yet'
        self.counts = dict(forwarded=0, dropped_other_session=0, dropped_no_publisher=0,
                           publishers_created=0, withdrawals=0)
        self.withdrawal_reasons = []

    def withdraw(self, reason):
        if self.publisher is not None:
            self.destroy(self.publisher)
            self.publisher = None
            self.counts['withdrawals'] += 1
            self.withdrawal_reasons = (self.withdrawal_reasons + [f'session {self.session}: {reason}'])[-RECENT:]
        self.session = None
        self.reason = reason

    def on_state(self, now, tap):
        self.tap, self.tap_receipt = tap, now
        session = tap.get('session') if isinstance(tap, dict) else None
        if not (isinstance(tap, dict) and tap.get('trusted') is True and type(session) is int and session > 0):
            reason = tap.get('reason') if isinstance(tap, dict) else 'malformed gate state'
            self.withdraw('vehicle gate not trusted: ' + str(reason or 'unknown'))
            return
        if self.publisher is not None and session == self.session:
            return
        if self.publisher is not None:
            self.withdraw(f'tap opened gate session {session}')
        if session <= self.highest:
            self.reason = (f'gate session {session} was closed in the replica; waiting for a new '
                           'tap session (restart the relay to force one)')
            return
        self.highest, self.session = session, session
        self.publisher = self.create()
        self.counts['publishers_created'] += 1
        self.reason = ''

    def on_data(self, session, payload):
        if self.publisher is None:
            self.counts['dropped_no_publisher'] += 1
            return False
        if session != self.session:
            self.counts['dropped_other_session'] += 1
            return False
        self.publish(self.publisher, payload)
        self.counts['forwarded'] += 1
        return True

    def tick(self, now, relay_error=''):
        """Periodic check from the mirror's status loop."""
        gap = None if self.last_tick is None else now - self.last_tick
        self.last_tick = now
        if relay_error:
            if self.publisher is not None or not self.reason.startswith('relay'):
                self.withdraw('relay: ' + relay_error)
        elif gap is not None and gap > self.stall_s:
            self.withdraw(f'mirror stalled for {gap:.2f} s')
        elif self.publisher is not None and now - self.tap_receipt > self.stale_s:
            self.withdraw('vehicle tap gate state stale')

    def status(self):
        tap = self.tap if isinstance(self.tap, dict) else {}
        trusted = self.publisher is not None
        return dict(trusted=trusted, session=self.session, highest_session=self.highest,
                    replica_publisher=trusted, vehicle_gid=tap.get('gid') if trusted else None,
                    reason=self.reason, recent_withdrawals=list(self.withdrawal_reasons),
                    tap={k: tap.get(k) for k in ('trusted', 'session', 'reason', 'publishers', 'stalls',
                                                 'sessions_closed', 'dropped_old_reader',
                                                 'dropped_graph_mismatch', 'recent_closures', 'detail')},
                    **self.counts)
