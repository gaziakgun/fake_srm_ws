"""SRM format, projection and goal checks.

The round-trip tests import the REAL yield-node parser and projection. They
skip cleanly when cuip_v2x_emergency_yield is not sourced; the generator never
imports it at runtime.
"""
import json
import math
import random
import struct
from types import SimpleNamespace

import pytest

from fake_srm_generator import srm_builder
from fake_srm_generator.projection import TmercProjection
from fake_srm_generator.trajectory import RateLock

EDNEY = (35.0422327201, -85.2983169612, 1.0)
ERIC = (35.042933984871695, -85.29827800324965, 0.9996)
POINTS = [(0.0, 0.0), (12.3, -4.5), (150.0, 80.0), (-950.0, 400.0), (1500.0, 2000.0),
          (-3000.0, 2500.0), (4000.0, -4000.0), (-4999.0, -4999.0)]


def f32(v):
    """MapProjectorInfo.scale_factor is float32."""
    return struct.unpack('f', struct.pack('f', v))[0]


def info(lat, lon, k, projector='TransverseMercator', datum='WGS84'):
    return SimpleNamespace(projector_type=projector, vertical_datum=datum, scale_factor=f32(k),
                           map_origin=SimpleNamespace(latitude=lat, longitude=lon, altitude=0.0))


def strict_loads(text):
    def reject(value):
        raise ValueError('nonfinite JSON constant ' + value)
    return json.loads(text, parse_constant=reject)


@pytest.mark.parametrize('origin', [EDNEY, ERIC])
def test_roundtrip_through_real_yield_parser_and_projection(origin):
    sub = pytest.importorskip('cuip_v2x_emergency_yield.srm_subscriber')
    mip = pytest.importorskip('cuip_v2x_emergency_yield.map_info_projection')
    msg = info(*origin)
    ours = TmercProjection.from_msg(msg)
    theirs = mip.MapInfoProjection(msg)
    for x, y in POINTS:
        lat, lon = ours.inverse(x, y)
        text = srm_builder.to_msg(srm_builder.build_srm(lat=lat, lon=lon)).data
        srm = sub.parse_srm(text, 19)
        assert srm.station_id == 19 and srm.intersection == 'fake_srm_test'
        bx, by = theirs.forward(srm.lat, srm.lon)
        assert math.hypot(bx - x, by - y) < 0.01, (x, y, bx, by)


def test_yield_parser_accepts_param_variants_and_rejects_wrong_station():
    sub = pytest.importorskip('cuip_v2x_emergency_yield.srm_subscriber')
    text = srm_builder.to_json(srm_builder.build_srm(
        lat=35.04, lon=-85.29, station_id=4294967295, lane=65535, signal_group=255,
        intersection='x'))
    assert sub.parse_srm(text, 4294967295).station_id == 4294967295
    with pytest.raises(ValueError):
        sub.parse_srm(srm_builder.to_json(srm_builder.build_srm(lat=35.04, lon=-85.29)), 20)


def test_exact_json_shape():
    d = strict_loads(srm_builder.to_json(srm_builder.build_srm(lat=35.0, lon=-85.0)))
    assert d == {
        'vehicle_type': 'emergency', 'request_type': 'preemptionRequest',
        'lat': 35.0, 'lon': -85.0, 'intersection': 'fake_srm_test',
        'srm': {'value': ['SignalRequestMessage', {
            'requestor': {'id': ['stationID', 19]},
            'requests': [{'request': {'inBoundLane': ['lane', 1], 'signalGroup': 1}}]}]},
        'fake_srm_test': True}


@pytest.mark.parametrize('bad', [math.nan, math.inf, -math.inf])
def test_nonfinite_never_emitted(bad):
    with pytest.raises(ValueError):
        srm_builder.build_srm(lat=bad, lon=-85.0)
    with pytest.raises(ValueError):
        srm_builder.build_srm(lat=35.0, lon=bad)
    with pytest.raises(ValueError):          # even a hand-made dict cannot be serialised
        srm_builder.to_json({'lat': bad})
    proj = TmercProjection(*('TransverseMercator', 'WGS84'), *EDNEY)
    with pytest.raises(ValueError):
        proj.inverse(bad, 0.0)
    with pytest.raises(ValueError):
        proj.inverse(0.0, bad)


def test_fuzz_output_is_always_finite_strict_json():
    proj = TmercProjection('TransverseMercator', 'WGS84', *EDNEY)
    rng = random.Random(7)
    for _ in range(2000):
        x, y = rng.uniform(-6000, 6000), rng.uniform(-6000, 6000)
        lat, lon = proj.inverse(x, y)
        text = srm_builder.to_json(srm_builder.build_srm(lat=lat, lon=lon))
        assert 'NaN' not in text and 'Infinity' not in text
        d = strict_loads(text)
        assert math.isfinite(d['lat']) and math.isfinite(d['lon'])


def test_outside_local_region_rejected():
    proj = TmercProjection('TransverseMercator', 'WGS84', *EDNEY)
    with pytest.raises(ValueError):
        proj.inverse(60000.0, 0.0)


@pytest.mark.parametrize('kind,datum', [('MGRS', 'WGS84'), ('LocalCartesianUTM', 'WGS84'),
                                        ('LocalCartesian', 'WGS84'), ('Local', ''),
                                        ('TransverseMercator', 'EGM2008')])
def test_only_transverse_mercator_wgs84(kind, datum):
    with pytest.raises(ValueError):
        TmercProjection.from_msg(info(*EDNEY, projector=kind, datum=datum))


def test_origin_cross_check():
    proj = TmercProjection.from_msg(info(*EDNEY))
    assert proj.check_origin(math.nan, math.nan) == ''
    assert proj.check_origin(EDNEY[0], EDNEY[1]) == ''
    assert 'does not match' in proj.check_origin(35.0423036111, -85.2988136944)


@pytest.mark.parametrize('field,value', [('station_id', -1), ('station_id', 2**32), ('lane', 65536),
                                         ('signal_group', 256), ('intersection', ''),
                                         ('vehicle_type', 'police'), ('request_type', 'priorityRequest'),
                                         ('station_id', 19.0)])
def test_static_fields_rejected(field, value):
    with pytest.raises(ValueError):
        srm_builder.build_srm(lat=35.0, lon=-85.0, **{field: value})


def test_qos_matches_yield_subscriber():
    from rclpy.qos import ReliabilityPolicy
    q = srm_builder.srm_qos()
    assert q.depth == 1 and q.reliability == ReliabilityPolicy.BEST_EFFORT


def test_goal_validation_requires_pass_distance_beyond_release():
    from fake_srm_generator.goal_check import check_goal
    g = SimpleNamespace(initial_gap_m=160.0, ambulance_speed_mps=15.0, publish_rate_hz=10.0,
                        max_duration_s=120.0, pass_distance_m=180.0, lateral_offset_m=0.0,
                        requestor_id=19)
    assert check_goal(g, 150.0, 20.0) == []
    g.pass_distance_m = 170.0
    assert any('pass_distance_m' in b for b in check_goal(g, 150.0, 20.0))
    g.pass_distance_m, g.publish_rate_hz = 180.0, math.nan
    assert check_goal(g, 150.0, 20.0) == ['all goal numbers finite']


class FakeClock:
    def __init__(self):
        self.t = 100.0

    def __call__(self):
        return self.t


def test_rate_lock_steady_without_drift():
    clock = FakeClock()
    rate = RateLock(0.1, clock)
    ticks = []
    for _ in range(50):
        clock.t += 0.013                       # loop work
        ticks.append(clock.t)
        rate.sleep(lambda s: setattr(clock, 't', clock.t + s))
    gaps = [b - a for a, b in zip(ticks, ticks[1:])]
    assert all(abs(g - 0.1) < 1e-9 for g in gaps)
    assert rate.late_ticks == 0


def test_rate_lock_overrun_does_not_burst():
    clock = FakeClock()
    rate = RateLock(0.1, clock)
    sleeps = []
    clock.t += 0.5                              # long stall (e.g. GC)
    rate.sleep(lambda s: sleeps.append(s))
    assert rate.late_ticks == 1
    rate.sleep(lambda s: sleeps.append(s))      # next tick still a full period away
    assert sleeps == [pytest.approx(0.1)]
