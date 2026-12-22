"""Architecture C observer GUI: observer only (no DDS participant, nothing sent, no command controls)."""
import ast
import json
import os
import socket
import time
from pathlib import Path

from vehicle_test_tools import arch_c_observer as O

SRC = Path(__file__).resolve().parents[1] / 'vehicle_test_tools' / 'arch_c_observer.py'


def test_observer_imports_no_ros_and_has_no_command_controls():
    tree = ast.parse(SRC.read_text())
    mods = {n.module or '' for n in ast.walk(tree) if isinstance(n, ast.ImportFrom)} | \
        {a.name for n in ast.walk(tree) if isinstance(n, ast.Import) for a in n.names}
    assert not any(m.startswith(('rclpy', 'std_srvs', 'tier4', 'fake_srm')) for m in mods), mods
    text = SRC.read_text()
    for forbidden in ('QPushButton', '.send(', 'sendall', 'call_async', 'create_publisher', 'create_client'):
        assert forbidden not in text, forbidden


def test_render_shows_alarms_first_and_tolerates_junk():
    lines = O.render(dict(coordinator=dict(state='WAITING', alarms=['context_lost_route']),
                          supervisor=dict(node_state='alive', operator_alarms=['h2_speed_lock'])))
    assert lines[0].startswith('!!! DBW: not reported')              # the DBW state always leads
    assert lines[1].startswith('*** ALARM') and 'context_lost_route' in lines[1] and 'h2_speed_lock' in lines[1]
    assert O.render(None) == ['(no status)']
    assert 'DBW: not reported' in O.render({})[0] and O.render({})[1].startswith('Coordinator')
    both = O.render(dict(dbw=_dbw('x', False, ['brake: ENABLED'], brake=dict(enabled=True, faults=[])),
                         coordinator=dict(alarms=['a'])))
    assert both[0].startswith('*** DBW ENABLED') and any(l.startswith('*** ALARM') for l in both)


def test_render_shows_the_compact_essentials_and_the_detailed_status_state():
    c = dict(state='STOPPING', compact=True, decision=dict(station=4026531841, cls='BEHIND_APPROACHING', tau_s=6.2,
                                                           distance_m=90.0), ownership='confirmed',
             own_source_in_gate=True, context_stale=['route'], detail_age_s=None)
    text = '\n'.join(O.render(dict(coordinator=c)))
    assert 'compact status' in text and 'detailed status off' in text
    assert '4026531841' in text and 'tau 6.2 s' in text and 'stop ownership confirmed' in text
    assert "context stale ['route']" in text
    c.update(detail_age_s=0.4, detail_tracks=2)
    assert 'detailed status 0.4 s old, 2 tracks' in '\n'.join(O.render(dict(coordinator=c)))


def test_render_shows_the_hil_integration_mode_note():
    note = 'HIL integration mode: AUTONOMOUS not required; no physical effect only while the DBW is not enabled'
    assert any(note in line for line in O.render(dict(coordinator=dict(state='IDLE', integration=note))))
    assert not any('integration' in line for line in O.render(dict(coordinator=dict(state='IDLE'))))


def _dbw(verdict, disabled, alarms=(), **reports):
    base = {k: dict(enabled=False, faults=[], age_s=0.1) for k in O.DBW_REPORTS}
    base.update(reports)
    return dict(verdict=verdict, disabled=disabled, alarms=list(alarms), reports=base,
                namespace='/raptor_dbw_interface', msgs_available=True, seen_this_session=[])


def test_render_shows_the_three_dbw_flags_and_no_banner_when_disabled():
    lines = O.render(dict(dbw=_dbw('DBW DISABLED', True), coordinator=dict(state='IDLE')))
    assert lines[0].startswith('DBW: DBW DISABLED')
    for key in O.DBW_REPORTS:
        assert f'{key} enabled False faults []' in lines[1]
    assert not any(l.startswith(('***', '!!!')) for l in lines)


def test_render_dbw_enabled_or_fault_is_an_abort_banner_first():
    d = _dbw('DBW ENABLED OR FAULT: ABORT (A11)', False, ['steering: ENABLED'],
             steering=dict(enabled=True, faults=[], age_s=0.0))
    d['seen_this_session'] = [dict(t=1.0, report='steering', kind='enabled')]
    lines = O.render(dict(dbw=d, coordinator=dict(state='IDLE')))
    assert lines[0].startswith('*** DBW ENABLED OR FAULT: ABORT') and 'steering: ENABLED' in lines[0]
    assert any('seen this session: steering enabled' in l for l in lines)
    d = _dbw('x', False, ['brake: fault fault_brake_system'], brake=dict(enabled=False, faults=['fault_brake_system']))
    assert O.render(dict(dbw=d))[0].startswith('*** DBW ENABLED OR FAULT: ABORT')


def test_render_dbw_unknown_is_a_do_not_arm_banner():
    d = _dbw('DBW UNKNOWN: do not arm (P4)', False, ['brake: no report'], brake=dict(enabled=None, faults=None))
    d['msgs_available'] = False
    lines = O.render(dict(dbw=d))
    assert lines[0].startswith('!!! DBW NOT VERIFIED DISABLED (P4): do not arm') and 'brake: no report' in lines[0]
    assert 'raptor_dbw_msgs not installed' in lines[1]


def test_render_shows_the_coordinator_interlock_and_the_arm_refusal():
    c = dict(state='IDLE', dbw_interlock=dict(verdict='DBW UNKNOWN: do not arm (P4)', blocking='brake report missing'),
             arm_refusal='DBW not verified disabled: brake report missing')
    text = '\n'.join(O.render(dict(dbw=_dbw('DBW DISABLED', True), coordinator=c)))
    assert 'DBW interlock (coordinator): DBW UNKNOWN: do not arm (P4)  blocking: brake report missing' in text
    assert 'last arm refusal: DBW not verified disabled: brake report missing' in text
    assert O.A11_BANNER not in text


def test_render_coordinator_dbw_alarm_raises_the_a11_banner_first():
    c = dict(state='STOPPING', alarms=['dbw_not_disabled'],
             dbw_interlock=dict(verdict='DBW ENABLED OR FAULT: ABORT (A11)', blocking='steering ENABLED'))
    lines = O.render(dict(dbw=_dbw('x', False, ['steering: ENABLED'], steering=dict(enabled=True, faults=[])),
                          coordinator=c))
    assert lines[0] == O.A11_BANNER and lines[1].startswith('*** DBW ENABLED OR FAULT')
    assert any(l.startswith('*** ALARM') and 'dbw_not_disabled' in l for l in lines)


def test_render_shows_the_status_truncated_note_under_the_coordinator_line():
    note = 'compact status truncated: dropped reason, decision (over the 1024 B bound)'
    lines = O.render(dict(dbw=_dbw('DBW DISABLED', True), coordinator=dict(state='STOPPING', status_truncated=note)))
    i = next(i for i, l in enumerate(lines) if l.startswith('Coordinator'))
    assert lines[i + 1] == f'  ** {note} **'
    assert not any('**' in l for l in O.render(dict(dbw=_dbw('DBW DISABLED', True), coordinator=dict(state='IDLE'))))


def _h2b(dbw, **coordinator):
    return dict(profile='vehicle_hil_h2b', mode_banner='H2b — DBW ENABLED — vehicle moving', operation_mode='AUTONOMOUS',
                ego=dict(speed_mps=3.0, age_s=0.02), dbw=dbw, coordinator=dict(state='IDLE', **coordinator))


def _enabled(**reports):
    d = _dbw('H2b DBW ENABLED: vehicle moving', False, [f'{k}: ENABLED' for k in O.DBW_REPORTS],
             **{k: dict(enabled=True, faults=[], age_s=0.02) for k in O.DBW_REPORTS})
    d['reports'].update(reports)
    d['enabled_all'] = True
    return d


def test_render_h2b_banner_leads_and_an_enabled_dbw_is_not_an_abort():
    lines = O.render(_h2b(_enabled()))
    assert lines[0].startswith('=== H2b — DBW ENABLED — vehicle moving ===') and 'AUTONOMOUS' in lines[0]
    assert lines[1].startswith('DBW: H2b DBW ENABLED')
    assert not any(l.startswith(('***', '!!!')) for l in lines)


def test_render_h2b_fault_unknown_takeover_and_the_coordinator_alarm():
    d = _enabled(brake=dict(enabled=True, faults=['fault_brake_system'], age_s=0.02))
    d.update(enabled_all=False, verdict='H2b DBW FAULT: ABORT (B)', alarms=['brake: fault fault_brake_system'])
    assert O.render(_h2b(d))[1].startswith('*** H2b DBW FAULT: ABORT')
    d = _dbw('H2b DBW UNKNOWN: do not arm / ABORT (B)', False, ['steering: stale (0.9 s)'])
    assert O.render(_h2b(d))[1].startswith('!!! H2b DBW NOT VERIFIED')
    d = _dbw('H2b DBW DISABLED: driver took over', True)
    assert O.render(_h2b(d))[1].startswith('H2b: DBW DISABLED (takeover)')
    lines = O.render(_h2b(_enabled(), alarms=['dbw_fault_or_unknown']))
    assert lines[1] == O.H2B_FAULT_BANNER and any(l.startswith('*** ALARM') for l in lines)


def test_render_h2_station_banner_never_displaces_the_dbw_lines():
    lines = O.render(dict(mode_banner='H2 — stationary — DBW must be DISABLED', profile='vehicle_hil_stop_only',
                          dbw=_dbw('DBW DISABLED', True), coordinator=dict(state='IDLE')))
    assert lines[0].startswith('DBW: DBW DISABLED') and lines[2] == '=== H2 — stationary — DBW must be DISABLED ==='


def test_reader_receives_and_never_sends(tmp_path):
    path = str(tmp_path / 's.sock')
    server = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    server.bind(path)
    server.listen(1)
    r = O.Reader(path)
    conn, _ = server.accept()
    conn.sendall((json.dumps(dict(coordinator=dict(state='IDLE'))) + '\n').encode())
    end = time.monotonic() + 3
    while r.latest is None and time.monotonic() < end:
        time.sleep(.02)
    assert r.latest == dict(coordinator=dict(state='IDLE'))
    conn.settimeout(1.)
    assert conn.recv(10) == b''                        # the observer shut down its write side
    conn.close()
    server.close()
    os.unlink(path)
