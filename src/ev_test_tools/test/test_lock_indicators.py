import os
import sys

sys.path.insert(0, os.path.dirname(__file__))
from fakes import make_snap  # noqa: E402

from ev_test_tools import indicators as I  # noqa: E402
from ev_test_tools.monitor import build_snapshot, evaluate_lock, flat_tracks, yield_process  # noqa: E402

G = dict(sim=True, vehicle=[], yield_pid=1, yield_params=['/a/sim_ev_classifier.yaml', '/tmp/launch_params_x'])
ST = dict(ev_classifier=dict(enabled=True, move_over=dict(enabled=True)),
          yield_mode=dict(enabled=True, mode='IN_LANE'))


def test_lock_ok_with_launch_generated_params():
    assert evaluate_lock(G, ST, 0.1, '0') == (True, 'sim + sim profile verified')


def test_lock_refuses_each_condition():
    cases = [
        (dict(G), ST, 0.1, '5', 'ROS_DOMAIN_ID'),
        (dict(G, vehicle=['/vehicle/pacmod_interface']), ST, 0.1, '0', 'vehicle'),
        (dict(G, sim=False), ST, 0.1, '0', 'planning simulator'),
        (dict(G, yield_pid=None), ST, 0.1, '0', 'yield node not running'),
        (dict(G, yield_params=['/a/vehicle_ev_classifier.yaml']), ST, 0.1, '0', 'profile'),
        (dict(G, yield_params=['/a/sim_ev_classifier.yaml', '/a/vehicle_in_lane_stop.yaml']), ST, 0.1, '0',
         'profile'),
        (dict(G, yield_params=[]), ST, 0.1, '0', 'profile'),
        (dict(G), None, None, '0', 'no yield node status'),
        (dict(G), ST, 5.0, '0', 'no yield node status'),
        (dict(G), dict(ev_classifier=dict(enabled=True, move_over=dict(enabled=False)), yield_mode=dict(enabled=True)), 0.1, '0', 'sim profile'),
        (dict(G), dict(ev_classifier=dict(enabled=True, move_over=dict(enabled=True))), 0.1, '0', 'pull-over sim profile'),
    ]
    for g, st, age, dom, why in cases:
        ok, reason = evaluate_lock(g, st, age, dom)
        assert not ok and why in reason, (g, reason)


def test_flat_tracks_unpacks_ambiguous_clusters():
    t = [dict(station=1), dict(cluster='ambiguous cluster (2 tracks)', tracks=[dict(station=2), dict(station=3)])]
    assert [x['station'] for x in flat_tracks(t)] == [1, 2, 3]


def test_yield_process_reads_params_files(tmp_path):
    p = tmp_path / '77'
    p.mkdir()
    (p / 'cmdline').write_bytes(b'\0'.join([b'python3', b'/i/lib/cuip_v2x_emergency_yield/emergency_yield',
                                            b'--ros-args', b'--params-file', b'/c/sim_ev_classifier.yaml',
                                            b'--params-file', b'/tmp/launch_params_1', b'']))
    (tmp_path / 'self').mkdir()
    assert yield_process(str(tmp_path)) == (77, ['/c/sim_ev_classifier.yaml', '/tmp/launch_params_1'])


def test_indicators_without_data_are_grey():
    s = build_snapshot({}, {}, {}, {}, (False, 'starting'))
    out = I.build(s)
    titles = [g['title'] for g in out['groups']]
    assert titles == ['Ambulance', 'V2X', 'Decision', 'Ego', 'Safety']
    colors = {i['name']: i['color'] for g in out['groups'] for i in g['items']}
    assert set(colors.values()) == {'grey'}
    assert out['big']['yield_state'] == '–' and out['plot'] == dict(ego_v=None, gap=None, tau=None)
    assert not any(I.enabled(s, None, None)[k] for k in ('run_a', 'start_yield', 'reset'))


def test_indicators_live_values_and_colours():
    s = make_snap(state='STOPPING', tau=12.0, cls='BEHIND_APPROACHING', fb=dict(gap_m=150.0), alarm=True,
                  stopped=('cuip_v2x_emergency_yield_watchdog',), mrm='MRM_OPERATING', lateral=-0.3,
                  goal_active=True)
    out = I.build(s, 'a')
    items = {i['name']: i for g in out['groups'] for i in g['items']}
    assert items['spawned']['color'] == 'green' and 'scenario a' in items['spawned']['text']
    assert 'behind' in items['gap']['text']
    assert items['tau']['color'] == 'red' and out['big']['tau_bar'] == 100
    assert out['big']['yield_state'] == 'STOPPING' and out['big']['yield_color'] == 'yellow'
    assert items['supervisor']['color'] == 'red' and items['watchdog stop']['text'] == 'ACTIVE'
    assert items['yield mode']['text'].startswith('IN_LANE:')
    assert items['shoulder']['text'] == '2011728 — 62 m ahead'
    assert items['MRM']['color'] == 'red' and items['lateral offset']['color'] == 'yellow'
    assert out['plot'] == dict(ego_v=10.0, gap=150.0, tau=12.0)


def test_button_enables():
    s = make_snap()
    e = I.enabled(s, None, None)
    assert e['run_a'] and e['run_all'] and e['reset'] and not e['stop'] and not e['operator_release']
    e = I.enabled(s, 'scenario a', None)
    assert not e['run_b'] and not e['reset'] and e['stop'] and e['confirm_resume'] and e['watchdog_recovery']
    e = I.enabled(make_snap(mo_state='HOLD_CLEARANCE'), 'scenario f2', None)
    assert e['operator_release']
    e = I.enabled(make_snap(hb_mode='on_shoulder', alarm=True), None, None)
    assert not e['watchdog_recovery']
    e = I.enabled(make_snap(lock=(False, 'no sim')), None, None)
    assert not any(e[k] for k in ('run_a', 'reset', 'engage', 'confirm_resume', 'watchdog_recovery'))
    assert e['shutdown'] and e['shutdown_all']


def test_wrong_domain_disables_starting():
    e = I.enabled(make_snap(lock=(False, "ROS_DOMAIN_ID is '128', the sim uses 0"), graph=dict(sim=False)), None, None)
    assert not e['start_sim'] and not e['start_yield'] and e['shutdown']
