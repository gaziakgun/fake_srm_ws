"""Unit tests of the BENCH ONLY stop-bridge bench tools (H2 B11 / S3 / S4). No ROS graph is created."""
import importlib.util
import os
import re
from pathlib import Path
from types import SimpleNamespace

import pytest
import yaml

from vehicle_test_tools import bench_world as W
from vehicle_test_tools import stop_bridge as B
from vehicle_test_tools.bench_vehicle_plant import Plant, refusal
from vehicle_test_tools.bench_view import summary
from vehicle_test_tools.bench_stack import domains_error

ROOT = Path(__file__).resolve().parents[1]
GOOD_ENV = {'ROS_LOCALHOST_ONLY': '1'}


# ------------------------------------------------------------------ domains and environment
@pytest.mark.parametrize('domains', [(5, 141, 142), (140, 5, 142), (140, 141, 5), (0, 141, 142), (127, 141, 142),
                                     (233, 141, 142), (140, 140, 142), (140, 141, 141), (140, 141, 140)])
def test_stack_refuses_operational_or_overlapping_domains(domains):
    assert 'Nothing was started' in domains_error(*domains)


def test_stack_accepts_three_distinct_bench_domains():
    assert domains_error(140, 141, 142) == ''


@pytest.mark.parametrize('domain', [5, 0, 127, 233, '140', None])
def test_plant_refuses_operational_domains(domain):
    assert 'Nothing was started' in refusal(domain, GOOD_ENV)


@pytest.mark.parametrize('env', [{}, {'ROS_LOCALHOST_ONLY': '0'}, dict(GOOD_ENV, CYCLONEDDS_URI='file:///v.xml'),
                                 dict(GOOD_ENV, FASTRTPS_DEFAULT_PROFILES_FILE='/x'),
                                 dict(GOOD_ENV, ROS_DISCOVERY_SERVER='1.2.3.4')])
def test_plant_refuses_non_isolated_environment(env):
    assert 'Nothing was started' in refusal(140, env)


def test_plant_main_refuses_domain_5_before_any_ros_import(monkeypatch):
    from vehicle_test_tools import bench_vehicle_plant
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    with pytest.raises(SystemExit) as info:
        bench_vehicle_plant.main(['--vehicle-domain', '5', '--log-file', '/dev/null'])
    assert 'Nothing was started' in str(info.value)


# ------------------------------------------------------------------ plant model
def test_plant_follows_gate_deceleration_through_the_actuator_lag():
    p = Plant(x=0., speed=8., cruise=8., tau=.2)
    for i in range(5):
        p.step(.02, (0., -1.5), i * .02)
    assert p.a_cmd == -1.5 and -1.5 < p.a_actual < 0.       # lagged, not instantaneous
    for i in range(400):
        p.step(.02, (0., -1.5), .1 + i * .02)
    assert p.speed == 0. and p.a_actual == 0.


def test_plant_treats_zero_velocity_field_with_non_negative_accel_as_stop():
    p = Plant(speed=5., tau=.05)
    p.step(.02, (0., 0.), 0.)
    assert p.a_cmd == -1.5


def test_plant_holds_speed_on_a_stale_gate_command():
    p = Plant(speed=6., tau=.2)
    for i in range(50):
        p.step(.02, None, i * .02)
    assert p.a_cmd == 0. and abs(p.speed - 6.) < 1e-9


def test_plant_reports_standstill_only_after_one_second_below_threshold():
    p = Plant(speed=0., tau=.2)
    assert not p.step(.02, (0., -1.5), 0.)
    assert not p.step(.02, (0., -1.5), .99)
    assert p.step(.02, (0., -1.5), 1.0)


def test_plant_never_goes_backwards():
    p = Plant(speed=.1, tau=.05)
    for i in range(100):
        p.step(.02, (-5., -3.), i * .02)
    assert p.speed == 0. and p.x >= 0.


def test_follower_command_is_bounded_p_control():
    p = Plant(speed=0., cruise=8.)
    assert p.follower_command() == (8., 1.)
    p.speed = 9.
    assert p.follower_command() == (8., -1.)


def test_plant_source_has_no_gate_or_stop_endpoints():
    text = (ROOT / 'vehicle_test_tools' / 'bench_vehicle_plant.py').read_text()
    code = '\n'.join(line for line in text.splitlines() if not line.lstrip().startswith('#'))
    body = code.split('def main', 1)[1]
    assert 'create_client' not in body and 'create_service' not in body
    assert 'SetStop' not in body and 'IsStopped' not in body
    assert "'/control/command/control_cmd'" in body           # only subscribed
    publishers = re.findall(r"pub\([A-Za-z]+, '([^']+)'", body)
    assert '/control/command/control_cmd' not in publishers
    assert not any('vehicle_cmd_gate' in t for t in publishers)


# ------------------------------------------------------------------ synthetic world
def test_world_osm_has_two_connected_same_direction_lanes():
    text = W.osm_text()
    assert text.count('<relation ') == 2 * W.SEGMENTS
    assert text.count('k="one_way" v="yes"') == 2 * W.SEGMENTS
    ids = [preferred for preferred, _ in W.route_segments()]
    assert ids == [W.EGO_BASE + k for k in range(W.SEGMENTS)]
    assert all(alts == [W.EGO_BASE + k, W.PASS_BASE + k] for k, (_, alts) in enumerate(W.route_segments()))


def test_world_projection_round_trip():
    proj = W.projection()
    lat, lon = proj.inverse(W.EGO_START_X, 0.)
    x, y = proj.forward(lat, lon)
    assert abs(x - W.EGO_START_X) < 1e-3 and abs(y) < 1e-3


def test_world_route_leaves_room_for_the_default_behind_gap():
    assert W.EGO_START_X >= 375. + 20.          # generator World.route(gap + 20) behind the ego


# ------------------------------------------------------------------ bench coordinator launch
def _launch_module():
    path = ROOT / 'launch' / 'stop_bridge_bench_coordinator.launch.py'
    spec = importlib.util.spec_from_file_location('bench_launch', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_bench_parameters_change_only_the_two_stop_services(tmp_path):
    installed = tmp_path / 'hil.yaml'
    installed.write_text(yaml.safe_dump({'/**': {'ros__parameters': {
        'deployment_profile': 'hil_stop_only', 'stop_service': '/control/vehicle_cmd_gate/set_stop',
        'watchdog': {'stop_service': '/control/vehicle_cmd_gate/set_stop', 'timeout_s': .5}, 'x': 1}}}))
    m = _launch_module()
    params = m.bench_parameters(installed)
    inner = params['/**']['ros__parameters']
    assert inner['stop_service'] == B.replica_service('yield')
    assert inner['watchdog']['stop_service'] == B.replica_service('watchdog')
    assert m.changed_keys(yaml.safe_load(installed.read_text()), params) == [
        '/**.ros__parameters.stop_service', '/**.ros__parameters.watchdog.stop_service']


def test_changed_keys_reports_any_other_difference():
    m = _launch_module()
    a = {'p': {'x': 1, 'w': {'t': .5}}}
    assert m.changed_keys(a, {'p': {'x': 2, 'w': {'t': .5}}}) == ['p.x']
    assert m.changed_keys(a, {'p': {'x': 1, 'w': {'t': .6}}}) == ['p.w.t']
    assert m.changed_keys(a, {'p': {'x': 1, 'w': {'t': .5}, 'new': 0}}) == ['p.new']


def test_installed_hil_profile_still_names_the_gate_service():
    """The bench never edits the installed profile: only its generated copy points at the bridges."""
    from ament_index_python.packages import get_package_share_directory
    path = Path(get_package_share_directory('cuip_v2x_emergency_yield')) / 'config' / 'hil_stop_only.yaml'
    if not path.exists():
        pytest.skip('installed yield predates the hil_stop_only profile (48912c7), e.g. 638e278')
    inner = yaml.safe_load(path.read_text())['/**']['ros__parameters']
    assert inner['stop_service'] == '/control/vehicle_cmd_gate/set_stop'
    assert inner.get('watchdog', {}).get('stop_service', '/control/vehicle_cmd_gate/set_stop') == \
        '/control/vehicle_cmd_gate/set_stop'


# ------------------------------------------------------------------ delivery and backend arguments
def test_bench_delivery_refuses_domain_5(monkeypatch):
    from vehicle_test_tools.stop_bridge_bench_delivery import validate_environment
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.delenv('CYCLONEDDS_URI', raising=False)
    with pytest.raises(PermissionError):
        validate_environment(5, 141, 142)
    validate_environment(140, 141, 142)


def test_bench_delivery_targets_only_the_hil_inputs():
    from vehicle_test_tools.stop_bridge_bench_delivery import TOPICS
    assert set(TOPICS.values()) == {'/v2x_hil/observations/srm', '/v2x_hil/observations/bsm'}


def _args(*extra):
    return ['--mode', 'simulation-validation', '--live-domain', '141', '--shadow-domain', '142',
            '--params-file', '/tmp/x.yaml', '--station-id', '0xf0000001', *extra]


def test_backend_accepts_the_bench_delivery_arguments():
    from vehicle_test_tools.backend import arguments
    o = arguments(_args('--stop-bridge-bench-delivery', '--vehicle-domain', '140'))
    assert o.stop_bridge_bench_delivery and o.vehicle_domain == 140


@pytest.mark.parametrize('extra, why', [
    (['--stop-bridge-bench-delivery', '--vehicle-domain', '5'], 'domain 5'),
    (['--stop-bridge-bench-delivery'], 'no vehicle domain'),
    (['--stop-bridge-bench-delivery', '--vehicle-domain', '140', '--simulator-delivery'], 'two deliveries'),
    (['--stop-bridge-bench-delivery', '--vehicle-domain', '140', '--fault-profile', 'delayed'], 'fault profile'),
    (['--vehicle-domain', '140'], 'vehicle domain without a delivery')])
def test_backend_refuses_bad_bench_arguments(extra, why):
    from vehicle_test_tools.backend import arguments
    with pytest.raises((ValueError, SystemExit)):
        arguments(_args(*extra))


def test_backend_refuses_the_bench_delivery_in_shadow_mode():
    from vehicle_test_tools.backend import arguments
    argv = _args('--stop-bridge-bench-delivery', '--vehicle-domain', '140')
    argv[1] = 'shadow'
    with pytest.raises(ValueError):
        arguments(argv)


def test_backend_still_has_no_clients():
    """The bench adds no resume or release path to the backend: operator calls live only in the panel's
    bench monitor, behind confirmation dialogs."""
    text = (ROOT / 'vehicle_test_tools' / 'backend.py').read_text()
    assert "raise PermissionError('Vehicle backend has no service clients, resume or stop-release path')" in text
    view = (ROOT / 'vehicle_test_tools' / 'bench_view.py').read_text()
    assert view.count('create_client(') == 2 and 'SetStop' not in view


# ------------------------------------------------------------------ panel summary
def _statuses(**over):
    base = dict(
        coordinator={'state': 'WAITING_FOR_AMBULANCE', 'reason': 'holding', 'recommended_action': 'request_stop',
                     'executed_action': 'request_stop', 'faults': [], 'ambulance_has_passed': False,
                     'release_checks_ready': False, 'stop_acknowledgment': {
                         'ownership_state': 'confirmed', 'hold_confirmed': True, 'outcome_unknown': False,
                         'standstill': {'confirmed_under_own_stop': True}},
                     'ev_classifier': {'tracks': [{'station': 4026531841, 'cls': 'BEHIND_APPROACHING',
                                                   'response': 'YIELD', 'distance_m': 40., 'tau_s': 3.}]}},
        supervisor={'node_state': 'alive', 'alarm': False, 'stop_held_in_gate': False, 'stop_acknowledgment': {}},
        bridge_yield={'state': 'ARMED', 'arm_conditions': {'A1': {'ok': True}}},
        bridge_watchdog={'state': 'ARMED', 'arm_conditions': {'A1': {'ok': True}}},
        relay={'ok': True, 'gate_trusted': True, 'gate_trust': {'session': 1}},
        plant={'speed': 0., 'x': 540., 'a_cmd': -1.5, 'a_sim': 0., 'gate_cmd_fresh': True, 'standstill': True},
        gate=['cuip_v2x_emergency_yield'])
    base.update(over)
    return base, {k: .1 for k in base}


def test_summary_is_labelled_bench_only_and_shows_every_required_field():
    statuses, ages = _statuses()
    text, interventions = summary(statuses, ages, {'active': True, 'relative_longitudinal_m': -40.,
                                                   'distance_m': 40.2, 'relative_catchup_time_s': 2.7, 'speed_mps': 15.})
    assert text.startswith('*** BENCH ONLY — NO PHYSICAL VEHICLE ***')
    for needle in ('BEHIND_APPROACHING', 'time to arrival (catch-up) 2.7 s', 'state WAITING_FOR_AMBULANCE',
                   'recommended action request_stop', 'executed BENCH action request_stop', 'stop ownership confirmed',
                   'watchdog stop held in gate False', 'coordinator bridge: ARMED', 'supervisor bridge: ARMED',
                   'gate trusted True', 'standstill confirmed under own stop: True', 'commanded accel -1.50',
                   "gate sources (mirrored is_stopped): ['cuip_v2x_emergency_yield']"):
        assert needle in text, needle
    assert interventions == []


def test_summary_lists_operator_interventions():
    statuses, ages = _statuses(
        bridge_yield={'state': 'DISARMED-FAULT', 'latched_fault': 'x', 'arm_conditions': {}},
        relay={'ok': False, 'gate_trusted': False},
        supervisor={'node_state': 'heartbeat lost', 'alarm': True, 'latch_reason': 'heartbeat missing',
                    'stop_acknowledgment': {}})
    statuses['coordinator'] = dict(statuses['coordinator'], faults=[{'name': 'release_response_timeout'}],
                                   stop_acknowledgment={'outcome_unknown': True})
    text, interventions = summary(statuses, ages)
    joined = ' '.join(interventions)
    assert 'coordinator bridge DISARMED' in joined and 'BOTH stop paths are disarmed' in joined
    assert 'release_response_timeout' in joined and 'supervisor alarm' in joined
    assert 'does not guarantee a held stop' in joined


def test_summary_flags_stale_statuses():
    statuses, ages = _statuses()
    ages = dict(ages, coordinator=9., bridge_watchdog=9.)
    text, interventions = summary(statuses, ages)
    assert 'COORDINATOR  (STATUS STALE OR MISSING)' in text
    assert any('supervisor bridge: no status' in x for x in interventions)


def test_summary_offers_confirm_only_when_the_coordinator_is_ready():
    statuses, ages = _statuses()
    statuses['coordinator'] = dict(statuses['coordinator'], ambulance_has_passed=True, release_checks_ready=True)
    _, interventions = summary(statuses, ages)
    assert any('CONFIRM RESUME' in x for x in interventions)


def test_panel_bench_mode_is_opt_in_and_labelled():
    text = (ROOT / 'vehicle_test_tools' / 'panel.py').read_text()
    assert "'--bench-vehicle-domain', type=int, default=None" in text
    assert text.count('BENCH ONLY — NO PHYSICAL VEHICLE') >= 3
    assert 'QMessageBox.question' in text.split('def bench_confirm', 1)[1].split('def bench_reset', 1)[0]
    assert 'QMessageBox.question' in text.split('def bench_reset', 1)[1].split('def closeEvent', 1)[0]


def test_stack_never_kills_by_pattern():
    text = (ROOT / 'vehicle_test_tools' / 'bench_stack.py').read_text()
    assert 'pkill' not in text and 'killall' not in text
    _ = SimpleNamespace, os   # keep imports explicit
