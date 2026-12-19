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
    assert lines[0].startswith('*** ALARM') and 'context_lost_route' in lines[0] and 'h2_speed_lock' in lines[0]
    assert O.render(None) == ['(no status)'] and O.render({})[0].startswith('Coordinator')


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
    note = 'HIL integration mode: AUTONOMOUS not required; no physical effect expected while not engaged'
    assert any(note in line for line in O.render(dict(coordinator=dict(state='IDLE', integration=note))))
    assert not any('integration' in line for line in O.render(dict(coordinator=dict(state='IDLE'))))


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
