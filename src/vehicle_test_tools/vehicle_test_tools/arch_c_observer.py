"""Architecture C observer GUI — OBSERVER ONLY (ARCH_C.md in cuip_v2x_emergency_yield). EXPERIMENTAL.

Reads the hil_test_station's read-only status socket (JSON lines) and shows it. It is NOT a DDS participant
(no rclpy import), sends nothing on the socket, and has no control that commands anything: arming, confirm,
reset and the injector are operated only in the station process.

DBW block (H2_TEST_CARD.md P4/A11): the station's read-only view of the three Raptor reports
{brake,accelerator_pedal,steering}_report: each `enabled` flag and fault flags. Shown first, with an ABORT
banner when any report is enabled or faulted and a "do not arm" banner when it cannot be verified.
It also shows the COORDINATOR's DBW interlock (the enforcement: arming refused, new stops blocked) and the last
arming refusal; the coordinator alarm dbw_not_disabled raises the A11 banner.

H2b (station --profile vehicle_hil_h2b, 2026-12-22): the station's `mode_banner` ("H2b — DBW ENABLED — vehicle
moving") leads the display. In H2b the DBW is EXPECTED to be enabled (no abort banner for it); a fault or an
unverified DBW, and the coordinator alarm dbw_fault_or_unknown, raise the abort banner; a takeover (DBW disabled) is
shown as such. The station's `status_truncated` note (compact status over its size bound) is shown under the
coordinator line. Older station output (no profile, no banner, no note) renders exactly as before.

  vehicle_test_arch_c_observer --status-socket /path/to/station.sock
"""
import argparse
import json
import socket
import sys
import threading
import time

TITLE = 'ARCH C OBSERVER — READ ONLY • REQUIRES VEHICLE TEAM REVIEW — not deployable until approved'


DBW_REPORTS = ('brake', 'accelerator_pedal', 'steering')


def render_dbw(dbw, h2b=False):
    """DBW lines (pure): banner first when the DBW is not verified disabled (H2b: when it is faulted or not
    verified; enabled is the expected state while the vehicle moves)."""
    if h2b:
        return render_dbw_h2b(dbw)
    if not isinstance(dbw, dict):
        return ['!!! DBW: not reported by the station: cannot verify the DBW is disabled (P4); do not arm !!!']
    reports = dbw.get('reports') or {}
    parts = []
    for key in DBW_REPORTS:
        r = reports.get(key) or {}
        parts.append(f"{key} enabled {r.get('enabled')} faults {r.get('faults')} age {r.get('age_s')} s")
    lines = [f"DBW: {dbw.get('verdict')}  ({dbw.get('namespace')}"
             + ('' if dbw.get('msgs_available', True) else '; raptor_dbw_msgs not installed') + ')',
             '  ' + ' | '.join(parts)]
    seen = dbw.get('seen_this_session') or []
    if seen:
        lines.append('  seen this session: ' + ', '.join(f"{e.get('report')} {e.get('kind')}" for e in seen))
    if dbw.get('disabled') is True:
        return lines
    reasons = ', '.join(dbw.get('alarms') or []) or 'unknown'
    if any((reports.get(k) or {}).get('enabled') or (reports.get(k) or {}).get('faults') for k in DBW_REPORTS):
        return [f'*** DBW ENABLED OR FAULT: ABORT (A11); press B; no R1 until disabled: {reasons} ***'] + lines
    return [f'!!! DBW NOT VERIFIED DISABLED (P4): do not arm: {reasons} !!!'] + lines


def render_dbw_h2b(dbw):
    """H2b DBW lines (pure)."""
    if not isinstance(dbw, dict):
        return ['!!! H2b DBW: not reported by the station: cannot verify the DBW; do not arm !!!']
    reports = dbw.get('reports') or {}
    parts = [f"{k} enabled {(reports.get(k) or {}).get('enabled')} faults {(reports.get(k) or {}).get('faults')} "
             f"age {(reports.get(k) or {}).get('age_s')} s" for k in DBW_REPORTS]
    lines = [f"DBW: {dbw.get('verdict')}  ({dbw.get('namespace')}"
             + ('' if dbw.get('msgs_available', True) else '; raptor_dbw_msgs not installed') + ')',
             '  ' + ' | '.join(parts)]
    seen = dbw.get('seen_this_session') or []
    if seen:
        lines.append('  seen this session: ' + ', '.join(f"{e.get('report')} {e.get('kind')}" for e in seen))
    reasons = ', '.join(r for r in (dbw.get('alarms') or []) if not r.endswith(': ENABLED')) or 'unknown'
    if any((reports.get(k) or {}).get('faults') for k in DBW_REPORTS):
        return [f'*** H2b DBW FAULT: ABORT, "STOP", safety driver presses B: {reasons} ***'] + lines
    if dbw.get('enabled_all') is True:
        return lines
    if dbw.get('disabled') is True:
        return ['H2b: DBW DISABLED (takeover) — R1 only once Autoware is not AUTONOMOUS'] + lines
    return [f'!!! H2b DBW NOT VERIFIED: do not arm; while armed ABORT (B): {reasons} !!!'] + lines


A11_BANNER = '*** A11: DBW NOT DISABLED WHILE ARMED: ABORT, safety driver presses B; no R1 until disabled ***'
H2B_FAULT_BANNER = '*** H2b: DBW FAULT OR UNKNOWN WHILE ARMED: ABORT, "STOP", safety driver presses B ***'


def render_interlock(c):
    """The coordinator's DBW interlock and arming refusal (pure)."""
    lines = []
    ilk = c.get('dbw_interlock')
    if isinstance(ilk, dict):
        lines.append(f"  DBW interlock (coordinator): {ilk.get('verdict')}"
                     + (f"  blocking: {ilk.get('blocking')}" if ilk.get('blocking') else ''))
    if c.get('arm_refusal'):
        lines.append(f"  last arm refusal: {c.get('arm_refusal')}")
    return lines


def render(summary):
    """Display lines for one station status summary (pure)."""
    if not isinstance(summary, dict):
        return ['(no status)']
    c = summary.get('coordinator') or {}
    s = summary.get('supervisor') or {}
    inj = summary.get('injector') or {}
    armed = c.get('armed') or {}
    h2 = c.get('h2') or {}
    dec = c.get('decision') or {}
    stale = c.get('context_stale') if 'context_stale' in c else c.get('context')
    detail = ('detailed status off' if c.get('detail_age_s') is None else
              f"detailed status {c.get('detail_age_s')} s old, {c.get('detail_tracks')} tracks")
    lines = [
        f"Coordinator: state {c.get('state')}  (status age {c.get('age_s')} s; "
        f"{'compact' if c.get('compact') else 'full'} status; {detail})",
        f"  armed {armed.get('armed')}  remaining {armed.get('remaining_s')} s  encounter_armed {c.get('encounter_armed')}",
        f"  alarms {c.get('alarms') or []}  faults {c.get('faults') or []}",
        f"  deciding track {dec.get('station')}  class {dec.get('cls')}  tau {dec.get('tau_s')} s  "
        f"distance {dec.get('distance_m')} m  passed {c.get('passed')}",
        f"  stop ownership {c.get('ownership')}  own source in gate {c.get('own_source_in_gate')}  "
        f"dispatch blocked {c.get('dispatch_blocked')}",
        f"  context stale {stale or []}",
        f"  H2 speed {h2.get('speed_mps')} m/s  blocking {h2.get('blocking')}",
        f"  release blockers {c.get('release_blockers') or []}",
        f"Supervisor: {s.get('node_state')}  alarm {s.get('alarm')}  latch {s.get('latch_reason')}",
        f"  operator alarms {s.get('operator_alarms') or []}",
        f"Gate sources: {summary.get('gate_sources')}",
        f"Injector: {'ACTIVE' if inj.get('active') else 'idle'}"
        + (f"  sending {inj.get('sending')}  {inj.get('speed_mps')} m/s  sent {inj.get('sent')}  "
           f"remaining {inj.get('remaining_s')} s" if inj.get('active') else ''),
    ]
    if c.get('integration'):
        lines.insert(1, f"  ** {c.get('integration')} **")
    if c.get('status_truncated'):
        lines.insert(1, f"  ** {c['status_truncated']} **")
    lines[1:1] = render_interlock(c)
    alarms = (c.get('alarms') or []) + (s.get('operator_alarms') or [])
    if alarms or s.get('alarm'):
        lines.insert(0, '*** ALARM: ' + ', '.join(sorted(set(alarms)) or [str(s.get('latch_reason'))]) + ' ***')
    banner = summary.get('mode_banner')
    h2b = summary.get('profile') == 'vehicle_hil_h2b' or str(banner or '').startswith('H2b')
    a11 = [A11_BANNER] if 'dbw_not_disabled' in (c.get('alarms') or []) else []
    if 'dbw_fault_or_unknown' in (c.get('alarms') or []):
        a11.append(H2B_FAULT_BANNER)
    mode = []
    if banner:
        ego = summary.get('ego') or {}
        mode = [f"=== {banner} ===" + (f"  (Autoware {summary.get('operation_mode')}, ego {ego.get('speed_mps')} m/s)"
                                         if h2b else '')]
    if h2b:              # H2b: the mode banner leads, then the DBW state (and its banners)
        return mode + a11 + render_dbw(summary.get('dbw'), h2b) + lines
    return a11 + render_dbw(summary.get('dbw')) + mode + lines      # H2: the DBW state (and its banners) always leads


class Reader:
    """Receives JSON lines from the station socket; never writes to it."""

    def __init__(self, path):
        self.path, self.latest, self.received, self.error = path, None, None, ''
        threading.Thread(target=self.run, daemon=True).start()

    def run(self):
        while True:
            try:
                with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as conn:
                    conn.connect(self.path)
                    conn.shutdown(socket.SHUT_WR)          # observer: nothing is ever sent
                    buf = b''
                    while True:
                        chunk = conn.recv(65536)
                        if not chunk:
                            break
                        buf += chunk
                        *lines, buf = buf.split(b'\n')
                        for line in lines:
                            try:
                                self.latest, self.received, self.error = json.loads(line), time.monotonic(), ''
                            except ValueError:
                                pass
            except OSError as exc:
                self.error = str(exc)
            time.sleep(1.)


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--status-socket', required=True)
    o = p.parse_args(argv)
    from PyQt5 import QtCore, QtWidgets
    app = QtWidgets.QApplication(sys.argv)
    window = QtWidgets.QWidget()
    window.setWindowTitle(TITLE)
    layout = QtWidgets.QVBoxLayout(window)
    title = QtWidgets.QLabel(TITLE)
    title.setStyleSheet('font-weight: bold')
    body = QtWidgets.QLabel('waiting for the station…')
    body.setStyleSheet('font-family: monospace')
    layout.addWidget(title)
    layout.addWidget(body)
    reader = Reader(o.status_socket)

    def refresh():
        age = None if reader.received is None else time.monotonic() - reader.received
        stale = age is None or age > 2.
        head = (f'STATION STATUS STALE ({reader.error or "no data"})' if stale else f'status age {age:.1f} s')
        body.setText('\n'.join([head] + render(reader.latest)))
    timer = QtCore.QTimer()
    timer.timeout.connect(refresh)
    timer.start(250)
    window.resize(1000, 420)
    window.show()
    sys.exit(app.exec_())


if __name__ == '__main__':
    main()
