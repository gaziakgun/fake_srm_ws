from dataclasses import replace
import json
import math
from pathlib import Path
import pytest
from vehicle_test_tools.model import Config, Ego, Engine, World, PRESETS
from vehicle_test_tools.policy import domains, graph_error
from vehicle_test_tools.shadow import ShadowAlgorithm
from cuip_v2x_emergency_yield.bsm_adapter import read_bsm
from cuip_v2x_emergency_yield.srm_adapter import read_srm


def engine(config, world, ego, logs=None, evaluate=None):
    output, cleared = [], []
    e = Engine(lambda messages, sample: output.append((messages, sample)),
               lambda: cleared.append(True), evaluate=evaluate or (lambda *_: {}), log_root=logs)
    e.isolation_error = ''
    e.lease(config.station_id, 10.)
    e.prepare(config, world, ego, 10.)
    return e, output, cleared


@pytest.mark.parametrize('key,value', [('gap_m', 0), ('gap_m', float('nan')), ('speed_mps', 56),
    ('rate_hz', 0), ('rate_hz', 51), ('duration_s', 301), ('duration_s', float('inf')),
    ('pass_m', -1), ('accuracy_m', 0), ('output_format', 'radio'), ('path_source', 'breadcrumb'),
    ('operating_mode', 'active'), ('station_id', 19), ('siren', 1), ('target_lanelet', '1,2'),
    ('response_type', 'invalid'), ('lateral_m', 11), ('scenario', 'crash')])
def test_invalid_config(key, value):
    with pytest.raises(ValueError):
        replace(Config(), **{key: value}).validate()


@pytest.mark.parametrize('name', list(PRESETS))
def test_preset_config_valid(name):
    Config(scenario=name, **PRESETS[name]).validate()


@pytest.mark.parametrize('format,sources', [('srm', {'srm'}), ('bsm', {'bsm'}), ('both', {'srm', 'bsm'})])
def test_formats_and_actual_message_decoding(format, sources, world, ego):
    e, output, _ = engine(Config(output_format=format, gap_m=100.), world, ego)
    sample = e.tick(ego, 10., 1800000000.)
    assert e.state == 'RUNNING'
    assert set(output[0][0]) == sources
    for source, value in output[0][0].items():
        text = json.dumps(value)
        obs = (read_bsm(text, 1800000000.) if source == 'bsm' else
               read_srm(text, 1800000000., monitored=[], prefer_j2735=True))
        x, y = world.projector.forward(obs.lat, obs.lon)
        assert x == pytest.approx(100., abs=.02)
        assert y == pytest.approx(0., abs=.02)
    assert sample['relative_longitudinal_m'] == pytest.approx(-100.)
    assert sample['relative_catchup_time_s'] == pytest.approx(10.)  # gap / (15-5)


def test_live_pose_route_relative_not_absolute_spawn(world):
    c = Config(gap_m=100.)
    a = Ego(400., 0., 0., 0., 5., 10.)
    e, out, _ = engine(c, world, a)
    e.tick(a, 10., 1800000000.)
    assert out[0][1]['x'] == pytest.approx(300.)


def test_duplicate_and_actual_cancel(world, ego):
    e, output, cleared = engine(Config(gap_m=100.), world, ego)
    with pytest.raises(ValueError, match='already active'):
        e.prepare(Config(), world, ego, 10.)
    e.tick(ego, 10., 1800000000.)
    e.finish('operator cancel', canceled=True)
    assert [s['state'] for s in e.history][-2:] == ['CANCELLING', 'COMPLETED']
    assert cleared
    assert not e.latest['srm_publishing'] and not e.latest['bsm_publishing']
    e.tick(replace(ego, receipt=11.), 11., 1800000001.)
    assert len(output) == 1


@pytest.mark.parametrize('failure', ['timeout', 'stale', 'lease', 'route_changed', 'isolation'])
def test_termination_and_no_further_publication(failure, world, ego):
    e, out, cleared = engine(Config(gap_m=100., duration_s=.1 if failure == 'timeout' else 120.), world, ego)
    e.tick(ego, 10., 1800000000.)
    now, current = 10.2, replace(ego, receipt=10.2)
    if failure == 'stale':
        current = replace(ego, receipt=9.)
    if failure == 'lease':
        now, current = 14., replace(ego, receipt=14.)
    if failure == 'route_changed':
        world.version += 1
    if failure == 'isolation':
        e.isolation_error = 'Unexpected bridge'
    e.tick(current, now, 1800000000.2)
    assert cleared and len(out) == 1
    assert e.state == ('COMPLETED' if failure == 'timeout' else 'ERROR')
    e.tick(current, now, 1800000000.2)
    assert len(out) == 1


@pytest.mark.parametrize('problem', ['map', 'route', 'projector', 'ego', 'stale_stamp'])
def test_missing_inputs_reject_before_publication(problem, world, ego):
    if problem == 'map': world.graph = None
    if problem == 'route': world.route_ids = []
    if problem == 'projector': world.projector = None
    if problem == 'ego': ego = None
    if problem == 'stale_stamp': ego = replace(ego, stamp_age_s=8.)
    with pytest.raises(ValueError):
        engine(Config(), world, ego)


@pytest.mark.parametrize('name', ['behind_shoulder', 'behind_no_shoulder'])
def test_shoulder_presets_fail_closed_without_verified_screen(name, world, ego):
    with pytest.raises(ValueError, match='disabled'):
        engine(Config(scenario=name), world, ego)


def test_oncoming_uses_mapped_opposite_lane(world, ego):
    e, out, _ = engine(Config(scenario='oncoming', gap_m=100., target_lanelet='3'), world, ego)
    e.tick(ego, 10., 1800000000.)
    sample = out[0][1]
    assert sample['x'] == pytest.approx(300.) and sample['y'] == pytest.approx(6.)
    assert abs(sample['yaw']) == pytest.approx(math.pi)


def test_wrong_way_reverses_heading_on_ego_lane(world, ego):
    e, out, _ = engine(Config(scenario='wrong_way', gap_m=100.), world, ego)
    e.tick(ego, 10., 1800000000.)
    assert out[0][1]['y'] == pytest.approx(0.)
    assert out[0][1]['closing_speed_mps'] == pytest.approx(20.)


def test_crossing_conflict_and_path_bounds(world, ego):
    e, out, _ = engine(Config(scenario='crossing', gap_m=50., target_lanelet='4'), world, ego)
    e.tick(ego, 10., 1800000000.)
    assert out[0][1]['x'] == pytest.approx(300.)
    assert out[0][1]['conflict'] is not None
    with pytest.raises(ValueError, match='outside mapped'):
        engine(Config(scenario='crossing', gap_m=500., target_lanelet='4'), world, ego)


def test_reject_unmapped_spawn_and_misaligned_heading(world, ego):
    with pytest.raises(ValueError, match='outside mapped'):
        engine(Config(gap_m=1500.), world, ego)
    with pytest.raises(ValueError, match='heading'):
        engine(Config(), world, replace(ego, yaw=math.pi))


def test_path_end_stops_not_extrapolates(world, ego):
    e, out, cleared = engine(Config(scenario='ahead', gap_m=799., speed_mps=10.), world, ego)
    e.tick(ego, 10., 1800000000.)
    e.tick(replace(ego, receipt=10.2), 10.2, 1800000000.2)
    assert cleared and len(out) == 1 and 'path end' in e.reason


def test_shadow_reuses_classifier_tau_and_source_selection(world, ego):
    e, out, _ = engine(Config(gap_m=100.), world, ego, evaluate=ShadowAlgorithm())
    for i in range(30):
        now = 10.+i*.11
        e.lease(e.config.station_id, now)
        e.tick(replace(ego, receipt=now), now, 1800000000.+i*.11)
    assert e.state == 'RUNNING', e.reason
    algorithm = out[-1][1]['algorithm']
    track = algorithm['tracks'][0]
    assert track['cls'] == 'BEHIND_APPROACHING'
    assert track['tau_s'] == pytest.approx(abs(track['s_rel_m'])/15., abs=.1)
    assert algorithm['input']['primary'] == 'bsm'
    assert not algorithm['execute_actions']


def test_unique_json_logs_and_terminal_reason(world, ego, tmp_path):
    paths = []
    for _ in range(2):
        e, _, _ = engine(Config(gap_m=100.), world, ego, logs=tmp_path)
        paths.append(e.recorder.path)
        e.tick(ego, 10., 1800000000.)
        e.finish('operator cancel', canceled=True)
    assert paths[0] != paths[1]
    records = [json.loads(s) for s in (paths[0]/'samples.jsonl').read_text().splitlines()]
    assert records[-1]['reason'] == 'operator cancel'
    assert (paths[0]/'config.json').exists()


@pytest.mark.parametrize('live,shadow,mode', [(0, 0, 'shadow'), (0, 191, 'active'), (-1, 191, 'shadow'), (0, 233, 'shadow')])
def test_domain_and_mode_boundary(live, shadow, mode):
    with pytest.raises(ValueError): domains(live, shadow, mode)


def test_graph_boundary_forbids_bridges_and_production_topics():
    assert not graph_error(['vehicle_test_backend', 'vehicle_test_panel'], ['/v2x_vehicle_test/observations/bsm'])
    assert graph_error(['domain_bridge'], [])
    assert graph_error(['vehicle_test_backend'], ['/v2x/bsm'])
    for topic in ['/initialpose', '/planning/mission_planning/route', '/control/command/control_cmd',
                  '/planning/scenario_planning/max_velocity', '/api/operation_mode/state']:
        assert graph_error(['vehicle_test_backend'], [topic])


@pytest.mark.parametrize('scenario,offset', [('roadside', -3.2), ('obstructing', -2.4)])
def test_stationary_map_consistent_presets(world, ego, scenario, offset):
    from cuip_v2x_emergency_yield.route_geometry import Lane, LaneGraph
    # Add a mapped right shoulder; scene at x=400 avoids the crossing at x=300.
    lane = Lane(5, [(0., -3.2), (1000., -3.2)],
                left=[(0., -1.5), (1000., -1.5)], right=[(0., -5.), (1000., -5.)],
                subtype='road_shoulder')
    world.graph = LaneGraph(list(world.graph.lanes.values())+[lane])
    e, out, _ = engine(Config(scenario=scenario, gap_m=200., speed_mps=0., lateral_m=offset,
                              response_type='stationary', siren=False), world, ego)
    e.tick(ego, 10., 1800000000.)
    assert out[0][1]['speed_mps'] == 0
    assert out[0][1]['y'] == pytest.approx(offset)


def test_runtime_ego_leaving_route_aborts(world, ego):
    e, out, cleared = engine(Config(gap_m=100.), world, ego)
    e.tick(ego, 10., 1800000000.)
    e.tick(replace(ego, y=30., receipt=10.2), 10.2, 1800000000.2)
    assert e.state == 'ERROR' and 'left the captured route' in e.reason
    assert len(out) == 1 and cleared
