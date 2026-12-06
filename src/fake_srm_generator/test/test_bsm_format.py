"""BSM output and the optional SRM fields, round-tripped through the REAL yield-node
adapters (skipped when cuip_v2x_emergency_yield is not sourced; the generator never
imports it at runtime)."""
import calendar
import json

import pytest

from fake_srm_generator import bsm_builder, srm_builder

UTC = float(calendar.timegm((2026, 12, 4, 12, 0, 0)))


def test_bsm_fields_and_units():
    b = bsm_builder.build_bsm(lat=35.0456, lon=-85.3097, station_id=19, source_utc=UTC+12.3456, msg_count=130,
                              heading_deg=90., speed_mps=15., elevation_m=-18.5, siren_active=False)
    core = b['value'][1]['coreData']
    assert b['messageId'] == 20 and b['value'][0] == 'BasicSafetyMessage'
    assert core == dict(msgCnt=2, id='00000013', secMark=12345, lat=350456000, long=-853097000, elev=-185,
                        speed=750, heading=7200)
    alerts = b['value'][1]['partII'][0]['partII-Value'][1]['vehicleAlerts']
    assert alerts['lightsUse'] == 'inUse' and alerts['sirenUse'] == 'notInUse'
    assert alerts['responseType'] == 'emergency'
    unknown = bsm_builder.build_bsm(lat=35., lon=-85., source_utc=UTC)['value'][1]['coreData']
    assert (unknown['speed'], unknown['heading'], unknown['elev']) == (8191, 28800, -4096)
    assert bsm_builder.sec_mark(UTC+59.99999) == 59999
    with pytest.raises(ValueError):
        bsm_builder.build_bsm(lat=95., lon=0.)
    with pytest.raises(ValueError):
        bsm_builder.validate_fields(station_id=19, response_type='ambulance')
    with pytest.raises(ValueError):
        bsm_builder.validate_fields(station_id=-1, response_type='emergency')


def test_bsm_round_trip_through_the_yield_adapter():
    adapter = pytest.importorskip('cuip_v2x_emergency_yield.bsm_adapter')
    b = bsm_builder.build_bsm(lat=35.0456, lon=-85.3097, station_id=19, source_utc=UTC+59.95, msg_count=4,
                              heading_deg=270., speed_mps=12.5, elevation_m=3.)
    obs = adapter.read_bsm(srm_builder.to_json(b), UTC+60.02)          # received after the minute rollover
    assert obs.station_id == 19 and obs.source == 'bsm'
    assert obs.source_timestamp == pytest.approx(UTC+59.95, abs=1e-3)
    assert obs.speed_mps == pytest.approx(12.5) and obs.heading_deg == pytest.approx(270.)
    assert obs.lightbar_active and obs.siren_active and obs.response_type == 'emergency'
    assert all(obs.q(k) == 'measured' for k in ('position', 'heading', 'speed', 'time', 'lightbar', 'siren',
                                               'response_type'))


def test_srm_optional_fields_round_trip_through_the_yield_adapter():
    adapter = pytest.importorskip('cuip_v2x_emergency_yield.srm_adapter')
    full = srm_builder.build_srm(lat=35.0456, lon=-85.3097, source_utc=UTC+1.5, msg_count=3, heading_deg=180.,
                                 speed_mps=10., position=True, elevation_m=2.)
    pos = full['srm']['value'][1]['requestor']['position']
    assert pos['position'] == {'lat': 350456000, 'long': -853097000, 'elevation': 20}
    obs = adapter.read_srm(json.dumps(full), UTC+1.6)
    assert obs.flags == () and obs.source_timestamp == pytest.approx(UTC+1.5, abs=1e-3)
    assert all(obs.q(k) == 'measured' for k in ('heading', 'speed', 'time', 'elevation'))
    legacy = adapter.read_srm(json.dumps(srm_builder.build_srm(lat=35.0456, lon=-85.3097)), UTC)
    assert all(legacy.q(k) == 'derived' for k in ('heading', 'speed', 'time'))


def test_perturbed_id_rotation_and_drop():
    from fake_srm_generator.bsm_builder import check_perturbation, perturbed_id
    assert perturbed_id(19, 50.) == 19
    assert [perturbed_id(19, t, 6.) for t in (0., 5.9, 6., 12.5, 18.)] == [19, 19, 1019, 2019, 3019]
    assert perturbed_id(19, 9.9, 0., 10., 3.) == 19
    assert perturbed_id(19, 10., 0., 10., 3.) is None
    assert perturbed_id(19, 12.9, 0., 10., 3.) is None
    assert perturbed_id(19, 13., 0., 10., 3.) == 19
    assert perturbed_id(4294967295, 6., 6.) == 999
    assert check_perturbation(0., 0., 0.) == []
    assert len(check_perturbation(-1., float('nan'), -2.)) == 3


def test_bsm_size_field_and_stationary_response_round_trip():
    b = bsm_builder.build_bsm(lat=35., lon=-85., source_utc=UTC, speed_mps=0., heading_deg=90., width_m=2.4,
                              length_m=7., response_type='stationary', siren_active=False)
    assert b['value'][1]['coreData']['size'] == {'width': 240, 'length': 700}
    assert 'size' not in bsm_builder.build_bsm(lat=35., lon=-85., source_utc=UTC)['value'][1]['coreData']
    assert bsm_builder.size_codes(2.5, None) == {'width': 250, 'length': 0}
    adapter = pytest.importorskip('cuip_v2x_emergency_yield.bsm_adapter')
    obs = adapter.read_bsm(srm_builder.to_json(b), UTC+.05)
    assert (obs.vehicle_width_m, obs.vehicle_length_m) == (2.4, 7.) and obs.response_type == 'stationary'
    assert adapter.emergency_active(obs)[0]           # lights on, siren off, stationary: active
