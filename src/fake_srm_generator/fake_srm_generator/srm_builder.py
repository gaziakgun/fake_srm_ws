"""SRM payload in the format cuip_v2x_emergency_yield parses (srm_subscriber.py).

std_msgs/String carrying JSON:

    {"vehicle_type": "emergency",
     "request_type": "preemptionRequest",
     "lat": <decimal deg, WGS84>, "lon": <decimal deg, WGS84>,
     "intersection": "<non-empty string>",
     "srm": {"value": ["SignalRequestMessage",
                       {"requestor": {"id": ["stationID", <station_id>]},
                        "requests": [{"request": {"inBoundLane": ["lane", <lane>],
                                                  "signalGroup": <signal_group>}}]}]},
     "fake_srm_test": true}

The yield node's parser is strict: wrong types, missing keys, duplicate keys
and NaN/Infinity reject the message. The optional J2735 fields are sent only when
requested (goal include_timestamps / include_heading_speed, or the node parameter
srm_optional_fields): timeStamp/second/sequenceNumber, and the requestor
position: position (Position3D lat/long 1e-7 deg, elevation 0.1 m), heading, speed. "fake_srm_test" is ignored by the parser and marks synthetic SRMs in bags.
"""
import json
import math

from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String


def srm_qos():
    # Matches the yield node's subscriber (BEST_EFFORT, depth 1): newest position only.
    return QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                      reliability=ReliabilityPolicy.BEST_EFFORT,
                      durability=DurabilityPolicy.VOLATILE)


def make_publisher(node, topic):
    return node.create_publisher(String, topic, srm_qos())


def _int_in(value, low, high, name):
    if type(value) is not int or not low <= value <= high:
        raise ValueError(f'{name} must be an int in [{low}, {high}], got {value!r}')
    return value


def validate_fields(*, station_id, lane, signal_group, intersection, vehicle_type, request_type):
    """Raise ValueError if the static fields would be rejected by the yield node."""
    _int_in(station_id, 0, 4294967295, 'station_id')
    _int_in(lane, 0, 65535, 'lane')
    _int_in(signal_group, 0, 255, 'signal_group')
    if not isinstance(intersection, str) or not intersection:
        raise ValueError('intersection must be a non-empty string')
    if vehicle_type != 'emergency':
        raise ValueError(f'vehicle_type {vehicle_type!r}: the yield node only accepts "emergency"')
    if request_type != 'preemptionRequest':
        raise ValueError(f'request_type {request_type!r}: the yield node only accepts '
                         '"preemptionRequest"')


def j2735_time_fields(utc):
    """(MinuteOfTheYear, DSecond ms) of a UTC time in seconds."""
    import calendar
    import time as _time
    year = _time.gmtime(utc).tm_year
    since = utc-calendar.timegm((year, 1, 1, 0, 0, 0))
    minute = int(since//60)
    second = min(59999, int(round((since-minute*60)*1000)))
    return minute, second


def build_srm(*, lat, lon, station_id=19, lane=1, signal_group=1, intersection='fake_srm_test',
              vehicle_type='emergency', request_type='preemptionRequest', source_utc=None, msg_count=None,
              heading_deg=None, speed_mps=None, position=False, elevation_m=None):
    """Optional J2735 fields: source_utc -> timeStamp/second, msg_count -> sequenceNumber,
    heading_deg (CW from north) / speed_mps -> requestor.position heading/speed,
    position -> requestor.position.position (the same lat/lon, elevation_m)."""
    lat, lon = float(lat), float(lon)
    if not (math.isfinite(lat) and math.isfinite(lon) and -90 < lat < 90 and -180 <= lon <= 180):
        raise ValueError(f'invalid lat/lon ({lat}, {lon})')
    validate_fields(station_id=station_id, lane=lane, signal_group=signal_group,
                    intersection=intersection, vehicle_type=vehicle_type,
                    request_type=request_type)
    body = {
        'requestor': {'id': ['stationID', station_id]},
        'requests': [{'request': {'inBoundLane': ['lane', lane], 'signalGroup': signal_group}}],
    }
    if source_utc is not None:
        body['timeStamp'], body['second'] = j2735_time_fields(source_utc)
    if msg_count is not None:
        body['sequenceNumber'] = int(msg_count) % 128
    if heading_deg is not None or speed_mps is not None or position:
        j2735 = position
        position = {}
        if j2735:
            position['position'] = {'lat': int(round(lat*1e7)), 'long': int(round(lon*1e7)),
                                    'elevation': -4096 if elevation_m is None
                                    else max(-4095, min(61439, int(round(elevation_m*10))))}
        if heading_deg is not None:
            position['heading'] = int(round((heading_deg % 360.)/.0125)) % 28800
        if speed_mps is not None:
            position['speed'] = {'transmisson': 'unavailable',
                                 'speed': min(8190, max(0, int(round(speed_mps/.02))))}
        body['requestor']['position'] = position
    return {
        'vehicle_type': vehicle_type,
        'request_type': request_type,
        'lat': lat,
        'lon': lon,
        'intersection': intersection,
        'srm': {'value': ['SignalRequestMessage', body]},
        'fake_srm_test': True,
    }


def to_json(srm_dict):
    # allow_nan=False: never emit NaN/Infinity (the parser rejects them).
    return json.dumps(srm_dict, allow_nan=False, separators=(',', ':'))


def to_msg(srm_dict):
    msg = String()
    msg.data = to_json(srm_dict)
    return msg
