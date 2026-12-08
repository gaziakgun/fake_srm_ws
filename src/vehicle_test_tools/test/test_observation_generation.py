"""Observation-only geometry, motion, wire payloads and clock-driven rate checks."""
from dataclasses import replace
import json
import math

import pytest

from cuip_v2x_emergency_yield.bsm_adapter import read_bsm
from cuip_v2x_emergency_yield.srm_adapter import read_srm
from cuip_v2x_emergency_yield.route_geometry import Lane, LaneGraph
from vehicle_test_tools.model import Config, PRESETS
from test_model import engine


@pytest.mark.parametrize('format', ['srm', 'bsm', 'both'])
@pytest.mark.parametrize('scenario', [
    'behind', 'ahead', 'stopped_ahead', 'oncoming', 'wrong_way', 'crossing',
    'roadside', 'obstructing',
])
def test_every_enabled_preset_motion_and_decoded_messages(world, ego, scenario, format):
    shoulder = Lane(5, [(0., -3.2), (1000., -3.2)],
                    left=[(0., -1.5), (1000., -1.5)],
                    right=[(0., -5.), (1000., -5.)], subtype='road_shoulder')
    world.graph = LaneGraph(list(world.graph.lanes.values()) + [shoulder])
    target = {'oncoming': '3', 'crossing': '4'}.get(scenario, '')
    c = Config(scenario=scenario, output_format=format, target_lanelet=target, **PRESETS[scenario])
    e, output, _ = engine(c, world, ego)
    utc = 1800000000.
    e.tick(ego, 10., utc)
    # Move ego independently. Ambulance motion stays on its captured mapped path;
    # it must not respawn relative to the new ego pose on each sample.
    moved_ego = replace(ego, x=ego.x+ego.speed, receipt=11.)
    e.tick(moved_ego, 11., utc+1.)
    assert e.state == 'RUNNING' and len(output) == 2, e.reason
    first, last = output[0][1], output[1][1]
    expected_spawn = {
        'behind': (-175., 0., 0.), 'ahead': (500., 0., 0.),
        'stopped_ahead': (350., 0., 0.), 'oncoming': (500., 6., math.pi),
        'wrong_way': (500., 0., math.pi),
        'roadside': (350., -3.2, 0.), 'obstructing': (350., -2.4, 0.),
    }
    if scenario == 'crossing':
        assert first['x'] == pytest.approx(300.)
        assert first['y'] == pytest.approx(first['conflict']['y']-c.gap_m)
        assert abs(first['conflict']['y']) <= 2.
        expected_yaw = math.pi/2
    else:
        x, y, expected_yaw = expected_spawn[scenario]
        assert (first['x'], first['y']) == pytest.approx((x, y))
    assert abs(math.remainder(first['yaw']-expected_yaw, 2*math.pi)) < 1e-8
    assert (last['x']-first['x'], last['y']-first['y']) == pytest.approx(
        (c.speed_mps*math.cos(expected_yaw), c.speed_mps*math.sin(expected_yaw)))
    expected_sources = {'srm', 'bsm'} if format == 'both' else {format}
    for messages, sample in output:
        assert set(messages) == expected_sources
        for source, message in messages.items():
            text = json.dumps(message, allow_nan=False)
            obs = (read_srm(text, sample['utc'], monitored=[], prefer_j2735=True) if source == 'srm'
                   else read_bsm(text, sample['utc']))
            assert obs.station_id == c.station_id
            assert obs.source_timestamp == pytest.approx(sample['utc'], abs=.002)
            assert world.projector.forward(obs.lat, obs.lon) == pytest.approx((sample['x'], sample['y']), abs=.02)
            assert obs.speed_mps == pytest.approx(c.speed_mps, abs=.02)
            assert obs.heading_deg == pytest.approx(sample['heading_deg'], abs=.02)
            if source == 'bsm':
                assert obs.response_type == c.response_type
                assert obs.siren_active == c.siren
                assert obs.lightbar_active


@pytest.mark.parametrize('rate', [1., 5., 10., 20., 50.])
def test_publication_rate_no_catchup_burst_and_cancel(world, ego, rate):
    c = Config(gap_m=100., rate_hz=rate, output_format='both')
    e, output, cleared = engine(c, world, ego)
    for index in range(2001):
        elapsed = index*.001
        now = 10.+elapsed
        e.lease(c.station_id, now)
        e.tick(replace(ego, receipt=now), now, 1800000000.+elapsed)
    samples = [sample for _, sample in output]
    times = [sample['elapsed_s'] for sample in samples]
    intervals = [b-a for a, b in zip(times, times[1:])]
    assert min(intervals) >= 1./rate-1e-8
    assert (len(samples)-1)/(times[-1]-times[0]) == pytest.approx(rate, rel=.06)
    # A delayed scheduler publishes one current observation, not a burst of old ones.
    before = len(output)
    e.lease(c.station_id, 14.)
    e.tick(replace(ego, receipt=14.), 14., 1800000004.)
    e.tick(replace(ego, receipt=14.), 14., 1800000004.)
    assert len(output) == before+1
    e.finish('operator canceled observations', canceled=True)
    assert cleared and e.state == 'COMPLETED'
    e.tick(replace(ego, receipt=14.2), 14.2, 1800000004.2)
    assert len(output) == before+1
