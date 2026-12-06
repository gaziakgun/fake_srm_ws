"""BSM payload in the format cuip_v2x_emergency_yield parses (bsm_adapter.py).

std_msgs/String carrying a J2735-style MessageFrame as JSON:

    {"messageId": 20,
     "value": ["BasicSafetyMessage",
               {"coreData": {"msgCnt": 0..127, "id": "<8 hex digits = station id>",
                             "secMark": <ms in the UTC minute>,
                             "lat": <1e-7 deg>, "long": <1e-7 deg>, "elev": <0.1 m>,
                             "speed": <0.02 m/s>, "heading": <0.0125 deg CW from north>},
                "partII": [{"partII-Id": 1,
                            "partII-Value": ["SpecialVehicleExtensions",
                                             {"vehicleAlerts": {"sspRights": 0,
                                                                "sirenUse": "inUse" | "notInUse",
                                                                "lightsUse": "inUse" | "notInUse",
                                                                "multi": "unavailable",
                                                                "responseType": "emergency"}}]}]}],
     "fake_srm_test": true}

The TemporaryID carries the SRM station id so the yield node matches the BSM and
SRM of one vehicle. "fake_srm_test" is ignored by the parser and marks synthetic
messages in bags.
"""
import math
import time

RESPONSE_TYPES = ('notInUseOrNotEquipped', 'emergency', 'nonEmergency', 'pursuit', 'stationary',
                  'slowMoving', 'stopAndGoMovement')


def sec_mark(utc):
    """DSecond: milliseconds within the UTC minute of ``utc``."""
    return min(59999, int((utc % 60.)*1000))


def validate_fields(*, station_id, response_type):
    if type(station_id) is not int or not 0 <= station_id <= 4294967295:
        raise ValueError(f'station_id must be an int in [0, 4294967295], got {station_id!r}')
    if response_type not in RESPONSE_TYPES:
        raise ValueError(f'response_type must be one of {RESPONSE_TYPES}, got {response_type!r}')


ROTATION_STEP = 1000


def check_perturbation(rotation_s, drop_start_s, drop_duration_s):
    """Goal-validation messages (empty: valid)."""
    bad = []
    if not (math.isfinite(rotation_s) and rotation_s >= 0):
        bad.append('bsm_id_rotation_s >= 0')
    if not (math.isfinite(drop_start_s) and drop_start_s >= 0):
        bad.append('bsm_drop_start_s >= 0')
    if not (math.isfinite(drop_duration_s) and drop_duration_s >= 0):
        bad.append('bsm_drop_duration_s >= 0')
    return bad


def perturbed_id(station_id, elapsed_s, rotation_s=0., drop_start_s=0., drop_duration_s=0.):
    """BSM TemporaryID at ``elapsed_s`` after the goal start, or None inside the drop window.
    Rotation: station_id + ROTATION_STEP*k, k = floor(elapsed / rotation_s) (mod 2^32)."""
    if drop_duration_s > 0 and drop_start_s <= elapsed_s < drop_start_s + drop_duration_s:
        return None
    k = int(elapsed_s // rotation_s) if rotation_s > 0 else 0
    return (station_id + ROTATION_STEP*k) % 4294967296


def accuracy_codes(accuracy_m):
    """J2735 PositionalAccuracy for a circular 1-sigma accuracy (<= 0: unavailable)."""
    if not math.isfinite(accuracy_m) or accuracy_m <= 0:
        return {'semiMajor': 255, 'semiMinor': 255, 'orientation': 65535}
    code = max(1, min(254, int(round(accuracy_m/.05))))
    return {'semiMajor': code, 'semiMinor': code, 'orientation': 0}


def size_codes(width_m, length_m):
    """J2735 VehicleSize (cm; 0 = unavailable) or None when neither is given (> 0)."""
    if not width_m and not length_m:
        return None
    w = 0 if not width_m else max(1, min(1023, int(round(width_m*100))))
    ln = 0 if not length_m else max(1, min(4095, int(round(length_m*100))))
    return {'width': w, 'length': ln}


def build_bsm(*, lat, lon, station_id=19, source_utc=None, msg_count=0, heading_deg=None, speed_mps=None,
              elevation_m=None, lightbar_active=True, siren_active=True, response_type='emergency',
              accuracy_m=None, width_m=None, length_m=None):
    """``heading_deg``/``speed_mps`` None -> the J2735 'unavailable' codes.
    ``width_m``/``length_m``: coreData.size (None / 0: not sent; one alone: the other 0).
    ``accuracy_m``: None -> no coreData.accuracy; <= 0 -> the 'unavailable' codes; else
    semiMajor = semiMinor = accuracy (0.05 m units, 254 = >= 12.7 m), orientation 0."""
    lat, lon = float(lat), float(lon)
    if not (math.isfinite(lat) and math.isfinite(lon) and -90 < lat < 90 and -180 <= lon <= 180):
        raise ValueError(f'invalid lat/lon ({lat}, {lon})')
    validate_fields(station_id=station_id, response_type=response_type)
    utc = time.time() if source_utc is None else source_utc
    core = {
        'msgCnt': int(msg_count) % 128,
        'id': f'{station_id:08X}',
        'secMark': sec_mark(utc),
        'lat': int(round(lat*1e7)),
        'long': int(round(lon*1e7)),
        'elev': -4096 if elevation_m is None else max(-4095, min(61439, int(round(elevation_m*10)))),
        'speed': 8191 if speed_mps is None else min(8190, max(0, int(round(speed_mps/.02)))),
        'heading': 28800 if heading_deg is None else int(round((heading_deg % 360.)/.0125)) % 28800,
    }
    if accuracy_m is not None:
        core['accuracy'] = accuracy_codes(accuracy_m)
    size = size_codes(width_m, length_m)
    if size is not None:
        core['size'] = size
    alerts = {'sspRights': 0, 'sirenUse': 'inUse' if siren_active else 'notInUse',
              'lightsUse': 'inUse' if lightbar_active else 'notInUse', 'multi': 'unavailable',
              'responseType': response_type}
    return {
        'messageId': 20,
        'value': ['BasicSafetyMessage', {
            'coreData': core,
            'partII': [{'partII-Id': 1, 'partII-Value': ['SpecialVehicleExtensions', {'vehicleAlerts': alerts}]}],
        }],
        'fake_srm_test': True,
    }
