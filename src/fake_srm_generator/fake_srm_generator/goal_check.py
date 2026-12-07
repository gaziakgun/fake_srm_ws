"""Goal validation (ROS-free, unit-testable)."""
import math


SCENARIOS = ('', 'behind', 'ahead', 'oncoming', 'parallel', 'path', 'parked')
LANELET_SCENARIOS = ('ahead', 'oncoming', 'path', 'parked')
RESPONSE_TYPES = ('notInUseOrNotEquipped', 'emergency', 'nonEmergency', 'pursuit', 'stationary',
                  'slowMoving', 'stopAndGoMovement')


def check_goal(g, release_distance_m, release_margin_m, path_source='lanelet'):
    """Goal validation, ROS-free so it is unit-testable. Returns a list of problems."""
    bad = []
    scenario = getattr(g, 'scenario', '')
    if scenario not in SCENARIOS:
        return [f'scenario in {SCENARIOS}']
    extra = [getattr(g, k, 0.) for k in ('stop_at_s', 'stop_duration_s', 'conflict_eta_s', 'latency_mean_s',
                                          'latency_jitter_s', 'drop_rate', 'clock_skew_s', 'cancel_after_s')]
    if not all(math.isfinite(v) for v in extra):
        return ['all goal numbers finite']
    if scenario in LANELET_SCENARIOS and path_source != 'lanelet':
        bad.append(f'scenario {scenario} needs ambulance_path_source lanelet')
    if scenario == 'path' and not getattr(g, 'path_lanelets', '').strip():
        bad.append('path_lanelets for scenario path')
    if min(getattr(g, 'stop_at_s', 0.), getattr(g, 'stop_duration_s', 0.), getattr(g, 'latency_mean_s', 0.),
           getattr(g, 'latency_jitter_s', 0.), getattr(g, 'cancel_after_s', 0.)) < 0:
        bad.append('stop/latency times >= 0')
    if not 0 <= getattr(g, 'drop_rate', 0.) < 1:
        bad.append('0 <= drop_rate < 1')
    values = (g.initial_gap_m, g.ambulance_speed_mps, g.publish_rate_hz, g.max_duration_s,
              g.pass_distance_m, g.lateral_offset_m)
    if not all(math.isfinite(v) for v in values):
        return ['all goal numbers finite']
    if g.initial_gap_m <= 0: bad.append('initial_gap_m > 0')
    if not 0 < g.ambulance_speed_mps <= 55: bad.append('0 < ambulance_speed_mps <= 55')
    if not 1 <= g.publish_rate_hz <= 50: bad.append('1 <= publish_rate_hz <= 50')
    if g.max_duration_s <= 0: bad.append('max_duration_s > 0')
    if abs(g.lateral_offset_m) > (120 if scenario == 'parallel' else 10):
        bad.append('|lateral_offset_m| <= 10 (parallel: 120)')
    need = release_distance_m + release_margin_m
    if g.pass_distance_m <= need and scenario not in ('ahead', 'path', 'parked'):
        bad.append(f'pass_distance_m > yield_release_distance_m + release_margin_m '
                   f'({release_distance_m:g} + {release_margin_m:g} = {need:g})')
    if not 0 <= g.requestor_id <= 4294967295: bad.append('requestor_id is a uint32')
    bad += check_scene(g)
    return bad


def check_scene(g):
    """Move Over scene fields (absent on old goals: defaults)."""
    bad = []
    num = {k: getattr(g, k, 0.) for k in ('restart_after_s', 'restart_within_m', 'restart_accel_mps2',
                                          'vehicle_width_m', 'vehicle_length_m', 'second_width_m', 'second_length_m')}
    if not all(math.isfinite(v) for v in num.values()):
        return ['scene numbers finite']
    if num['restart_after_s'] < 0 or num['restart_accel_mps2'] < 0:
        bad.append('restart_after_s, restart_accel_mps2 >= 0')
    for k in ('vehicle_width_m', 'second_width_m'):
        if not 0 <= num[k] <= 10.23:
            bad.append(f'0 <= {k} <= 10.23')
    for k in ('vehicle_length_m', 'second_length_m'):
        if not 0 <= num[k] <= 40.95:
            bad.append(f'0 <= {k} <= 40.95')
    rt = getattr(g, 'response_type', '')
    if rt and rt not in RESPONSE_TYPES:
        bad.append(f'response_type in {RESPONSE_TYPES} or empty')
    if (getattr(g, 'restart_on_distance', False) or num['restart_after_s'] > 0) and \
            getattr(g, 'scenario', '') != 'parked':
        bad.append('restart_* needs scenario parked')
    return bad
