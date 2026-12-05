"""Test perturbations of the published messages (pure; EV classifier input tests).

- SRM position offset / drift (BSM vs SRM position conflict): the SRM position (wrapper
  lat/lon and, when sent, requestor.position) is moved along the vehicle heading by
  ``srm_offset_m(t)`` (+ = ahead of the true position). The BSM keeps the true position.
- BSM kinematics bias (measured vs derived disagreement): only the REPORTED speed /
  heading of the BSM are biased; the true path (and so the positions) is unchanged.
- Second vehicle: a second emergency vehicle with its own station id, offset
  longitudinally (+ = behind the first, along the path) and laterally (+ = left of the
  first) from the first one, same speed. Optionally with rotating BSM ids as well.
- BSM accuracy / noise: ``bsm_accuracy_m`` is reported in coreData.accuracy, and white
  Gaussian noise (``bsm_noise_sigma``) is added to the BSM position (SRM unchanged).
"""
import math

from .bsm_builder import ROTATION_STEP


def srm_offset_m(elapsed_s, offset_m=0., drift_mps=0., start_s=0., end_s=0., max_m=0.):
    """SRM position offset (m, along the heading) at ``elapsed_s`` after the goal start:
    ``offset_m + drift_mps*(elapsed_s - start_s)`` inside [start_s, end_s) (end_s 0 = to
    the end), 0 outside; |offset| capped at ``max_m`` (0 = no cap)."""
    if elapsed_s < start_s or (end_s > 0 and elapsed_s >= end_s):
        return 0.
    off = offset_m + drift_mps*(elapsed_s - start_s)
    if max_m > 0:
        off = max(-max_m, min(max_m, off))
    return off


def offset_xy(x, y, yaw, along_m, left_m=0.):
    """(x, y) moved ``along_m`` along yaw (ENU, rad) and ``left_m`` to its left."""
    c, s = math.cos(yaw), math.sin(yaw)
    return x + along_m*c - left_m*s, y + along_m*s + left_m*c


def biased_kinematics(heading_deg, speed_mps, heading_bias_deg=0., speed_bias_mps=0.):
    """Reported (heading_deg 0..360 clockwise from north, speed >= 0) after the bias."""
    return (heading_deg + heading_bias_deg) % 360., max(0., speed_mps + speed_bias_mps)


def second_station_id(first_id, second_id=0):
    """Second vehicle's station id: ``second_id`` or first_id + 1 (mod 2^32)."""
    return second_id if second_id else (first_id + 1) % 4294967296


def rotated_id(station_id, elapsed_s, rotation_s=0., phase_s=0.):
    """station_id + ROTATION_STEP*k, k = floor((elapsed + phase) / rotation_s); stable
    when rotation_s is 0."""
    if rotation_s <= 0:
        return station_id
    k = int(max(0., elapsed_s + phase_s) // rotation_s)
    return (station_id + ROTATION_STEP*k) % 4294967296


def bsm_accuracy(accuracy_m):
    """build_bsm ``accuracy_m``: None (not sent) for 0, else the value (<0: unavailable)."""
    return None if accuracy_m == 0 else accuracy_m


def bsm_noise_sigma(accuracy_m, noise_m):
    """Per-axis BSM position noise: ``noise_m`` > 0; 0 = matching the reported accuracy;
    < 0 = none."""
    if noise_m > 0:
        return noise_m
    if noise_m < 0:
        return 0.
    return max(0., accuracy_m)


def noisy_xy(x, y, sigma, rnd):
    """(x, y) plus white Gaussian noise ``sigma`` per axis (``rnd``: random.Random)."""
    if sigma <= 0:
        return x, y
    return x + rnd.gauss(0., sigma), y + rnd.gauss(0., sigma)


def check_goal(g):
    """Goal-validation messages for the perturbation fields (empty: valid)."""
    bad = []
    finite = {k: getattr(g, k) for k in (
        'srm_position_offset_m', 'srm_position_drift_mps', 'srm_offset_start_s', 'srm_offset_end_s',
        'srm_offset_max_m', 'bsm_speed_bias_mps', 'bsm_heading_bias_deg', 'second_longitudinal_m',
        'second_lateral_m', 'second_rotation_phase_s', 'bsm_accuracy_m', 'bsm_position_noise_m')}
    bad += [f'{k} finite' for k, v in finite.items() if not math.isfinite(v)]
    if bad:
        return bad
    for k in ('srm_offset_start_s', 'srm_offset_end_s', 'srm_offset_max_m', 'second_rotation_phase_s'):
        if getattr(g, k) < 0:
            bad.append(f'{k} >= 0')
    if g.srm_offset_end_s and g.srm_offset_end_s <= g.srm_offset_start_s:
        bad.append('srm_offset_end_s > srm_offset_start_s (or 0)')
    if g.bsm_accuracy_m > 12.7 or g.bsm_position_noise_m > 20:
        bad.append('bsm_accuracy_m <= 12.7 and bsm_position_noise_m <= 20')
    if abs(g.bsm_speed_bias_mps) > 50:
        bad.append('|bsm_speed_bias_mps| <= 50')
    if g.second_vehicle:
        if abs(g.second_longitudinal_m) > 500 or abs(g.second_lateral_m) > 20:
            bad.append('|second_longitudinal_m| <= 500 and |second_lateral_m| <= 20')
        if g.second_longitudinal_m == 0 and g.second_lateral_m == 0:
            bad.append('second vehicle offset != 0')
        if g.second_station_id and g.second_station_id == (g.requestor_id or None):
            bad.append('second_station_id != requestor_id')
    return bad
