# fake_srm_generator

Action server for testing `cuip_v2x_emergency_yield` without a real ambulance.
It reads the ego pose and simulates an ambulance that comes up **from behind on the path the ego has actually driven**, overtakes the ego and drives away.
While it runs, it publishes fake SRMs in the yield node's format, plus an RViz marker.

The generator does **not** depend on the yield package at runtime.

## Build and test
```bash
cd ~/fake_srm_ws
source /opt/ros/humble/setup.bash && source <autoware>/install/setup.bash   # autoware_map_msgs
colcon build --symlink-install && source install/setup.bash
colcon test && colcon test-result --verbose
```
The round-trip tests feed generator output through the yield node's real `parse_srm()` and `MapInfoProjection.forward()`.
They only run when `cuip_v2x_emergency_yield` is sourced. Otherwise they are skipped.

## SRM format (what the yield node parses)
The SRM is `std_msgs/String` JSON on `/v2x/srm`, published BEST_EFFORT with depth 1 (the same QoS as the yield node's subscriber):
```json
{"vehicle_type":"emergency","request_type":"preemptionRequest",
 "lat":35.04,"lon":-85.29,"intersection":"fake_srm_test",
 "srm":{"value":["SignalRequestMessage",{"requestor":{"id":["stationID",19]},
        "requests":[{"request":{"inBoundLane":["lane",1],"signalGroup":1}}]}]},
 "fake_srm_test":true}
```
- `lat` and `lon` are WGS84 decimal degrees. NaN/Infinity are never emitted.
- The yield node does not read heading, speed or timestamps. It estimates speed from the SRM **arrival times**, so SRMs go out on a fixed-rate schedule with no catch-up bursts.

## BSM output (EV classifier inputs)
`output_format` (parameter, or the goal field of the same name): `srm` (default, legacy), `bsm` or
`both`. BSMs are J2735-style BasicSafetyMessage JSON on `bsm_topic` (`/v2x/bsm`, `bsm_rate_hz`
10 Hz) built by `bsm_builder.py`: coreData `id` = the station id (8 hex digits), `secMark`,
`lat`/`long`/`elev`, measured `speed`/`heading`, plus partII SpecialVehicleExtensions
vehicleAlerts (`lightbar_active`, `siren_active`, `response_type` parameters). The yield node
counts a BSM only with responseType emergency or stationary and the lights or the siren in
use. `coreData.size` is sent when the goal sets a vehicle size (see Move Over scenes).

Goal fields for the classifier input tests (0 = off):
- `bsm_id_rotation_s`: the BSM TemporaryID becomes `station_id + 1000*k` every this many
  seconds (k = 0, 1, ...); the SRM keeps `station_id`. The yield node needs the rotated ids in
  its allowlist, or an empty allowlist;
- `bsm_drop_start_s`, `bsm_drop_duration_s`: no BSM in this window after the goal start (SRMs
  continue), to exercise the fallback to the SRM.

Conflict / consistency perturbations (`perturbations.py`; goal fields, 0 / false = off):
- `srm_position_offset_m`, `srm_position_drift_mps`: the SRM position (wrapper `lat`/`lon`
  and, when sent, `requestor.position`) is moved along the vehicle heading by
  `offset + drift*(t - srm_offset_start_s)` (+ = ahead of the true position) inside
  [`srm_offset_start_s`, `srm_offset_end_s`) (end 0 = to the end), capped at
  `srm_offset_max_m` (0 = no cap). The BSM keeps the true position: a BSM/SRM conflict.
  Example: drift 0 -> 20 m over 20 s = `srm_position_drift_mps: 1, srm_offset_max_m: 20`;
- `bsm_speed_bias_mps`, `bsm_heading_bias_deg`: added to the REPORTED BSM speed / heading
  only; the true path and positions are unchanged (measured vs derived disagreement);
- `second_vehicle`: a second emergency vehicle, station `second_station_id` (0 = first + 1),
  `second_longitudinal_m` behind (+) the first along the path and `second_lateral_m` to its
  left (+), same speed, BSM/SRM as `output_format`. `second_rotate_ids`: its BSM id rotates
  with `bsm_id_rotation_s` too (`second_station_id + 1000 k`), `second_rotation_phase_s`
  ahead of the first one's rotation (0 = simultaneous). The goal ends when both have passed;
- `bsm_accuracy_m`: reported BSM `coreData.accuracy` (semiMajor = semiMinor, 1 sigma,
  orientation 0); 0 = not sent, < 0 = the "unavailable" codes. `bsm_position_noise_m`: white
  Gaussian noise sigma per axis on the BSM position (SRM unchanged); 0 = the same as
  `bsm_accuracy_m` (matching), < 0 = none. Seeded by `random_seed` (+2).

Move Over scenes (scenario `parked`, `ambulance_path_source: lanelet`; goal fields, 0 / '' /
false = off):
- `scenario: parked`: the vehicle stands `initial_gap_m` ahead of the ego along the route,
  `lateral_offset_m` from the lane centreline (- = right: about -3.2 m is on the shoulder or
  past the curb of a 3 m lane, -2.4 m partly blocks the lane, 0 is mid-lane). It is exempt
  from the `pass_distance_m` start check;
- `restart_after_s`, or `restart_on_distance` + `restart_within_m`: it starts moving (to
  `ambulance_speed_mps` at `restart_accel_mps2`, 0 = 2.0) this long after the goal start, or
  once the ego base_link is within `restart_within_m` behind its centre (red-light release,
  restart during the approach / alongside);
- `response_type` (BSM responseType for this goal, '' = the node parameter, e.g.
  `stationary`) and `siren_off` (lights on, siren notInUse);
- `vehicle_width_m` / `vehicle_length_m` and `second_width_m` / `second_length_m`: BSM
  `coreData.size` (cm) of each vehicle; 0 = not sent. The RViz markers use these sizes;
- the goal ends when the ego is `pass_distance_m` past the scene, when a restarted vehicle has
  driven `pass_distance_m` + 100 m, or at `max_duration_s`.

`srm_optional_fields: true` adds the J2735 optional SRM fields (timeStamp/second/sequenceNumber,
requestor.position with heading and speed).

## Map projection
- The map projection comes **only** from `/map/map_projector_info`, received at runtime (latched).
- Only `TransverseMercator` with `WGS84` is accepted. The inverse is the same pyproj `tmerc` CRS the yield node builds, so lat/lon maps back to the identical map XY.
- Until a valid projector arrives, every goal is rejected and nothing is published.
- At startup the node logs the received `projector_type`, origin and `scale_factor`.
- `map_origin_lat/lon` are optional. If set, they are only a cross-check: when they don't match the received origin, the projector is rejected.

## Parameters (`config/fake_srm.yaml`)
| Parameter | Meaning |
|---|---|
| `odom_topic` | Ego odometry. Default `/localization/kinematic_state`. |
| `srm_topic` | SRM topic. Default `/v2x/srm`. |
| `projector_topic` | Projector topic. Default `/map/map_projector_info`. |
| `station_id` | Default 19. |
| `lane`, `signal_group`, `intersection`, `vehicle_type`, `request_type` | SRM fields. The defaults are values the yield node accepts. Invalid values stop the node at startup. |
| `odom_timeout_s` | Default 0.5. |
| `yield_release_distance_m`, `yield_release_confirmation_s`, `release_margin_m` | Copies of the yield node's release settings, used only to validate goals. |

## Run
```bash
ros2 launch fake_srm_generator fake_srm.launch.py
ros2 action send_goal --feedback /simulate_emergency_approach \
  fake_srm_interfaces/action/SimulateEmergencyApproach \
  "{initial_gap_m: 160.0, ambulance_speed_mps: 15.0, publish_rate_hz: 10.0, max_duration_s: 120.0, pass_distance_m: 220.0, lateral_offset_m: 0.0, requestor_id: 19}"
```
To cancel, press Ctrl+C on the send_goal terminal. Publishing stops immediately.

## How the yield node reacts (cuip_v2x_emergency_yield, distance-only policy)
- **Distance:** the Euclidean map-XY distance between the ego and the latest SRM position. It does not use arc length. Feedback `distance_m` reports the same quantity.
- **Trigger:** the distance stays ≤ 100 m for 0.5 s, **and** the ego is in AUTONOMOUS with a route set. If either is missing, the node stays IDLE.
- **Release:** the distance stays > 150 m for 2 s of SRM samples. The 100–150 m band is hysteresis.
- **SRM timeout (1 s without an SRM):** behaviour depends on the yield node version.
  - Up to `vehicle-deployment-profile` (353224b): an active yield is **held** until fresh radius clearance; a timeout never releases it.
  - Branch `fix/velocity-clear-and-srm-hold`: the SRM-timeout hold policy (`srm_hold.*`) applies. If the ambulance was last seen ahead and moving away, the yield is released after 2 s. Otherwise it is held for up to 30 s, then released. The operator can release at any time with `ros2 service call /emergency_yield/release_yield std_srvs/srv/Trigger`. A new SRM cancels the timeout.
  - Cancelling a goal mid-yield is therefore a valid test of these timeout paths.

### Choosing `pass_distance_m`
- When the goal ends, SRMs stop. The ambulance must have been outside 150 m for at least 2 s by then.
- The goal is rejected unless `pass_distance_m` > 150 + `release_margin_m` (20 m by default).
- The worst case is a stopped ego, where the closing speed equals the ambulance speed.
- Recommended: `pass_distance_m ≥ 150 + v_amb × (2 s + 1 s margin)`. At 15 m/s that is **≥ 195 m; use 220 m**.
- With 180 m and a stopped ego, clearance was confirmed only on the very last status tick before the SRMs stopped.

## Behaviour
- The ambulance starts `initial_gap_m` behind the ego, measured along the driven path. If the ego hasn't moved, the path is extrapolated straight back.
- It advances at `ambulance_speed_mps`, overtakes the ego, then continues straight along the ego's heading.
- Feedback `gap_m` is the arc length: > 0 while the ambulance is behind, < 0 once it is ahead.
- The goal succeeds once the ambulance is `pass_distance_m` ahead. If `max_duration_s` is reached first, the goal ends with `success = passed`.
- The goal aborts, and publishing stops, if odometry is older than `odom_timeout_s`. Up to `odom_timeout_s` of SRMs may still go out based on the last pose.
- A goal is rejected if: another goal is running, there is no fresh odometry, or there is no valid projector.

## Known Autoware issue (velocity limit selector)
- `external_velocity_limit_selector` handles a `VelocityLimitClearCommand` on an **empty** table by publishing its uninitialised `max_velocity 0.0`. The velocity smoother then stops the ego.
- Old behaviour, up to `vehicle-deployment-profile` (353224b): `cuip_v2x_emergency_yield` sent such a clear at every startup, even with `execute_actions:=false`.
- Fixed on branch `fix/velocity-clear-and-srm-hold`: the yield node clears only a limit it has published itself in the same process (also at shutdown). Verified in the planning simulator on 2026-12-02: starting and stopping the node leaves `/planning/scenario_planning/max_velocity` unchanged.
- Test tools must follow the same rule. Never send a clear for a sender that has no active limit.
