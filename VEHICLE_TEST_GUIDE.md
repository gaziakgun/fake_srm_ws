# V2X Vehicle Test Panel — shadow only

This dedicated panel creates synthetic SRM/BSM observations relative to live ego
localization and the active route. It never commands the ego vehicle. The original
simulation panel is unchanged and remains a separate tool.

Implementation branch: `feature/vehicle-test-panel`, in
`/home/gazi/v2x_emergency_ws/vehicle_panel_ws/src/fake_srm_ws`.
Nothing is deployed or pushed. This implementation is validated in isolated ROS
contexts, not certified for a vehicle test session.

Eight presets can run when their mapped geometry and live inputs satisfy validation.
The two shoulder-dependent behind presets remain disabled: fresh occupancy,
vehicle/planner limits and a complete shoulder screening pipeline are not connected
to this shadow backend. The backend rejects those requests as well as disabling
Start in the frontend. It does not infer shoulder availability from a drawn polygon.
Native maneuver feasibility, shoulder selection and steering factor generation are
therefore unavailable in shadow evaluation. Production outputs, when present, can
still be inspected read-only in the separate monitoring tab.

## Existing architecture and reuse

Inspected source/launch/configuration in `fake_srm_ws`, `ev_pullover_ws`,
`v2x_emergency_ws`, `ev_classifier_work` and the installed/source Autoware interfaces
in `cuip_aai_ws` before implementation.

| Existing component | Finding / reuse |
|---|---|
| `fake_srm_generator` action server | Reads live odometry, route, binary map and map projector. Uses monotonic elapsed time and wall UTC, not `/clock`. Contains no ego initialization service. Defaults publish on production `/v2x/srm` and `/v2x/bsm`, so it is not launched here. |
| Generator geometry | `PolylinePath`, predecessor extension and conflict search are reused. Its straight extrapolation beyond map ends is prohibited by the new model. No fixed edney pose or mission goal is reused. |
| Generator message builders | SRM and BSM encoding, emergency alert fields and projection are reused unchanged. |
| `SimulateEmergencyApproach` | Existing action type is reused on a new isolated action name. Field mapping below is explicit; unsupported perturbation/restart options are rejected. |
| Existing Qt/RViz panel and `ev_test_tools` | Simulation automation initializes localization, clears/sets routes, engages, applies caps, confirms resume, recovers stops and kills nodes. None is imported by the vehicle panel. Shared data types/builders are reused; the three-control vehicle UI is independent. |
| Classifier and coordinator | Pure `bsm_adapter`, `srm_adapter`, `EvCoordinator`, route geometry and `YieldDecision` run inside the shadow backend. BSM remains primary, SRM fallback; classifier timing formulas are unchanged. |
| ROS yield coordinator and supervisor | Not instantiated. A dry-run flag alone would leave production publishers/service clients on the graph. Production status/heartbeat/watchdog are subscription-only inputs. |
| Vehicle deployment launch/profiles | Existing profiles can enable real stop commands. They are not launched, edited or replaced. No vehicle profile enables pull-over as part of this work. |
| Work journals / previous vehicle plan | Contain staged active-control test commands. Those commands do not belong to this panel and must not be combined with this shadow workflow. |

## Isolation boundary

```text
Already running Autoware (live DDS domain, default 0)
  localization / map / projector / route / operation mode / algorithm diagnostics
                 |
                 v  subscriptions only; zero publishers, clients or services
       vehicle_test_live_reader
                 |
                 v  in-process read-only state; no ROS observation bridge
Shadow DDS domain (default 191), loopback transport only
  vehicle_test_backend: action + bounded generator + pure algorithm evaluation
    -> /v2x_vehicle_test/observations/srm
    -> /v2x_vehicle_test/observations/bsm
    -> /v2x_vehicle_test/status
    -> /v2x_vehicle_test/markers
  vehicle_test_panel: operator lease, own action start/cancel, own marker clearing
  vehicle_test_rviz: dedicated viewer, no initialization/goal tools
```

Live and shadow domains must differ. `ROS_LOCALHOST_ONLY=1` is mandatory and set by
both executables. Custom Cyclone DDS configuration is removed from these processes'
environment. Run on the same computer as Autoware; a networked remote-live bridge
is deliberately unsupported. No synthetic data goes into perception, obstacles,
production V2X topics, the radio, planning or actuation.

The live reader rejects publisher/client/service creation. Its rclpy parameter-event
publisher is removed immediately during initialization. The shadow backend also
rejects publishers outside its fixed test allowlist and all service clients. ROS
argument/remap overrides are not accepted by the backend. It has no execution flag,
production control code, subprocess launcher or recovery command.

At startup and during execution, the shadow graph must contain only the dedicated
backend, panel, viewer and optional `vehicle_test_inspector`. RViz's generated TF
listener is allowed only alongside the viewer and cannot publish data. Unexpected
nodes, bridges or non-test topics lock startup and terminate running publication.
Graph checks are repeated at 5 Hz. This is application isolation using separate
DDS domains and loopback, not a cryptographic DDS security enclave. Do not add domain
bridges or rename unrelated nodes to the allowlisted names.

## Dependencies and build

Use the existing ROS Humble, Autoware messages, lanelet2 Python conversion, pyproj,
numpy, PyQt5, fake generator/interfaces and pull-over algorithm overlays. No pip
installation or Autoware source/configuration change is required.

```bash
source /opt/ros/humble/setup.bash
source /home/gazi/cuip_aai_ws/install/setup.bash
source /home/gazi/v2x_emergency_ws/install/setup.bash
source /home/gazi/fake_srm_ws/install/setup.bash
source /home/gazi/ev_pullover_ws/install/setup.bash
cd /home/gazi/v2x_emergency_ws
colcon --log-base vehicle_panel_ws/log build \
  --base-paths vehicle_panel_ws/src/fake_srm_ws/src/vehicle_test_tools \
  --build-base vehicle_panel_ws/build --install-base vehicle_panel_ws/install \
  --symlink-install
```

The existing simulation/generator overlays remain in place; only the new package
is built. `tools/vehicle_test_panel/env.sh` sources this order and selects Cyclone
DDS plus loopback transport. For shell inspection commands, source it first.

## Startup

Connect only to an already running Autoware environment. This workflow starts no
simulator, mission, production yield node or supervisor. During implementation use
an isolated ROS fixture or simulator; do not deploy to the real vehicle.

Backend terminal:

```bash
/home/gazi/v2x_emergency_ws/vehicle_panel_ws/src/fake_srm_ws/tools/vehicle_test_panel/run_vehicle_test_backend.sh
```

Optional scenario logs and explicit domains:

```bash
/home/gazi/v2x_emergency_ws/vehicle_panel_ws/src/fake_srm_ws/tools/vehicle_test_panel/run_vehicle_test_backend.sh \
  live_domain:=0 shadow_domain:=191 \
  log_root:=/home/gazi/v2x_emergency_ws/validation/vehicle_shadow_runs
```

Panel terminal:

```bash
/home/gazi/v2x_emergency_ws/vehicle_panel_ws/src/fake_srm_ws/tools/vehicle_test_panel/run_vehicle_test_panel.sh \
  --live-domain 0 --shadow-domain 191
```

Optional dedicated RViz terminal:

```bash
/home/gazi/v2x_emergency_ws/vehicle_panel_ws/src/fake_srm_ws/tools/vehicle_test_panel/run_vehicle_test_rviz.sh
```

For another shadow domain, set `VEHICLE_TEST_SHADOW_DOMAIN=192` before the RViz
script and pass the same domain to backend/panel. Do not load the existing
simulation RViz configuration: it includes production topics and control tools,
which will fail the shadow graph check.

## Status and prerequisites

Start remains disabled unless backend status is fresh, isolation is verified,
localization is fresh, and map/route are available. The backend repeats validation
independently of the UI. Live odometry must be finite, map-frame, quaternion-normalized,
received within 0.5 s, and stamped within 1 s of wall time (future tolerance 0.2 s).
This initial implementation requires wall-clock odometry; a simulator that stamps
only simulated time needs a separate validated time adapter and is rejected.

The map projector must be TransverseMercator/WGS84. Empty, repeated, disconnected
or missing route lanelets are rejected. Ego must match the route and heading.
Binary map conversion errors appear in status. Latched map/route/projector data
need not be republished periodically; a change invalidates the captured scenario.
Loss of localization, map, route, projector or isolation stops publication.

Vehicle status displays connection, ego pose/heading/speed, current lanelet, route,
operation mode, generator availability and production yield heartbeat freshness.
Unavailable production diagnostics remain unavailable; they do not authorize motion.

## Scenario configuration

| Preset | Geometry / special requirement |
|---|---|
| Behind approaching | Gap behind live ego along preferred route and mapped predecessors. |
| Moving ahead | Gap ahead on captured route. |
| Stopped ahead | Zero speed, center on the route. |
| Oncoming | Explicit mapped opposite-direction target lanelet covering the requested ahead station; zero added lateral offset. |
| Wrong way | Ego route in reverse direction; zero added lateral offset. |
| Crossing | Explicit mapped target lanelet with a nonparallel conflict ahead of ego; gap is distance before that conflict along the crossing lane. |
| Roadside stationary | Zero speed, stationary response, siren off; center must be in a mapped shoulder and footprint clear of road polygons. |
| Partially obstructing | Zero speed, stationary response, siren off; footprint must overlap a road polygon at the chosen offset. |
| Behind, shoulder available | Disabled until full live shoulder/occupancy screening is connected. |
| Behind, no eligible shoulder | Disabled until absence can be established by that same screening pipeline. |

Gap 0.1–1500 m, moving speed >0–55 m/s, lateral offset ±10 m, rate 1–50 Hz,
maximum duration 0.1–300 s, pass distance 0–1000 m and BSM accuracy 0.05–12.7 m
are validated. Stationary presets require exactly zero speed. Moving presets
require positive speed. Speed can be edited in m/s or mph, with synchronized
values. Response type, siren state and SRM/BSM/both are editable. Path source is
bounded live lanelet geometry only; breadcrumb extrapolation is intentionally
unavailable. The optional target ID currently accepts a single lanelet, not an
intersection regulatory-element ID or a custom lanelet sequence.

Review the displayed parameter JSON before starting. Publication starts only after
the backend accepts those values and constructs a valid mapped spawn. The accepted
start pose, actual configuration and predicted conflict are also shown in status.
No absolute simulation pose or mission goal is used.

## Running, canceling and clearing

1. Choose a preset; adjust the gap to the mapped distance available at the current
   live pose. For oncoming/crossing, enter a suitable target lanelet.
2. Check status and review actual parameters, then **Start Virtual Emergency Vehicle**.
   Only one action can be active. Duplicate requests are rejected.
3. Observe RUNNING status, message counts, pose, heading, speed, longitudinal/lateral
   distances, distance to ego, closing speed, elapsed time and publication rates.
4. **Cancel Virtual Emergency Vehicle** sends a real ROS action cancellation request.
   Wait for COMPLETED and stopped publication. Cancellation clears synthetic markers and discards the scenario’s pure test tracks.
   The last sample is retained as history with `active=false`, not as a fresh observation.
5. **Clear Test Visualization** deletes only this tool's markers and is refused while
   an action is active. It never releases a stop, clears a hold or resets an algorithm.

Lifecycle: IDLE → VALIDATING → STARTING → RUNNING; cancellation adds CANCELLING,
then COMPLETED. Validation/runtime faults report ERROR. Scenarios also end at the
configured duration, pass distance or mapped path end. Path ends are never
extrapolated. Runtime validation also checks ego remains on the captured corridor.

The panel renews an action-owner lease every 0.5 s. If the panel exits or loses its
connection, publication stops within 3 s of the last lease. Marker lifetimes are
1 s; a backend crash therefore leaves no permanently visible vehicle. Closing the
panel requests cancellation before it shuts down its ROS context. A backend exit
stops its own publisher processes; it never changes a production hold/watchdog.

## Timing and algorithm monitoring

The **Live EV / timing** tab shows relative constant-speed catch-up time separately
from classifier tau. For a behind vehicle, classifier tau retains gap divided by
ambulance route speed. Relative catch-up uses gap divided by the positive relative
closing speed; nonclosing cases report null. Oncoming tau retains the classifier's
meeting-speed rule. No classifier timing formula was changed.

The **Shadow algorithm** tab runs the existing pure adapters, fusion, classifier,
coordinator, follow/Move Over policies and yield decision. Source selection, track
freshness, classes/transitions, trigger/decision reasons, requested speed, flags
and warnings are shown. Hypothetical autonomous readiness allows intent evaluation
while manually driving; this assumption is explicit in status. Stop acceptance
and resume readiness remain false, and no returned action intent is executed.
Consequently a requested physical stop can remain pending; there is no fabricated
successful maneuver or automatic resume. Shadow requested lateral offset, shoulder
and native planning factors are null/empty where unassessed.

The **Production monitor (read only)** tab shows independently received coordinator,
heartbeat, watchdog, speed/lateral requests and planning factors with receipt ages.
These are existing production outputs, not responses to the isolated synthetic EV.
Never interpret a stale production output as a synthetic test result.

## RViz

The provided viewer uses fixed frame `map`, grid and `/v2x_vehicle_test/markers`.
Magenta markers are explicitly labeled SYNTHETIC and show pose/orientation, ID,
scenario, speed, distance and the captured trajectory. Crossing adds a conflict
sphere. The trajectory is downsampled for display. Geometry is horizontal; synthetic
altitude uses the live ego altitude rather than a lanelet elevation profile. Shoulder highlighting is
unavailable while shoulder selection is blocked. No marker enters perception.
Pan/zoom to the live map coordinates; the viewer does not initialize localization
or publish an interactive goal. TF subscriptions are remapped into the test
namespace. The dedicated viewer was checked with a virtual display.

## Logs and export

Logging is optional through `log_root`. Each run gets a timestamp plus UUID directory:

- `config.json`: accepted scenario configuration.
- `samples.jsonl`: UTC samples with ego/EV kinematics, relative distances, classifier
  tau, relative catch-up, classification/decision history, source/freshness data,
  requested speed/lateral/shoulder values, warnings and heartbeat/watchdog snapshots.
- The final JSON line records completion/cancellation/error reason and end UTC.

The status panel retains the log directory after completion. JSONL is the supported
export; no bag or radio capture is started. Existing output directories are never
overwritten. Missing metrics are null or explicitly NOT_ASSESSED.

## Troubleshooting

| Symptom | Action |
|---|---|
| ROS DISCONNECTED | Check backend process and matching shadow domain; do not engage/reset anything from this tool. |
| Isolation not verified | Inspect unexpected shadow nodes/topics. Stop this test and remove the unrelated bridge/tool yourself; the backend cannot kill it. |
| No localization | Confirm already running Autoware publishes fresh map-frame wall-clock odometry on the documented topic. |
| Map/projector missing | Confirm latched map/projector and TransverseMercator/WGS84 support. Other projectors are unsupported. |
| Map conversion error | Check overlay order and matching Autoware/lanelet2 bindings. No fallback to fixed coordinates. |
| Spawn outside geometry | Reduce gap or choose a valid mapped target/offset. No synthetic straight extension is permitted. |
| Shoulder preset disabled | Full occupancy and shoulder eligibility integration is a remaining requirement, not an operator override. |
| Shadow policy waits for stop acceptance | Expected: shadow mode never fabricates or executes the physical stop. |
| Production heartbeat/watchdog unavailable | These optional read-only diagnostics may not be running. Shadow output is separate. |
| Cancel after panel loss | Wait at most 3 s for lease expiry, then check no new test observations. No stop-release action is taken. |

## Tests and shutdown

Source the environment script above. For ROS tests use a writable log directory:

```bash
export ROS_LOG_DIR=/tmp/vehicle_test_ros_logs QT_QPA_PLATFORM=offscreen
cd /home/gazi/v2x_emergency_ws
python3 -m pytest -q vehicle_panel_ws/src/fake_srm_ws/src/vehicle_test_tools/test
```

The integration test uses localhost domains 210/211 with a deterministic decoded
map fixture and real ROS odometry/action transport. It exercises all message
formats, underlying action cancellation, duplicate requests, timeout, panel loss,
unknown-bridge detection and absence of production outputs/service calls. It does
not connect to a vehicle. Core tests cover map-relative generation, unavailable
inputs, stale data, bounds, mode/isolation policy and logging. The Qt test uses
an offscreen display. See `VEHICLE_TEST_RESULTS.md` for the recorded checks.

After a manual run, cancel the scenario and wait for publication to stop. Close
the panel, Ctrl-C its backend launch, then close this dedicated RViz. These tools
start no Autoware processes, so leave the independently managed Autoware environment
under its existing operator's control. Do not use simulation shutdown/recovery
scripts or reset a production hold to finish this test. Stop a ROS CLI daemon only
if you started one for inspection and no other session needs it.

## Remaining requirements before active closed-course testing

This branch provides observation/shadow tests only. It has no active-control mode.
Before any separately reviewed active testing, resolve:

- Connect fresh occupancy, vehicle/planner limits and complete production shoulder
  screening; validate both currently disabled shoulder presets and selected-shoulder
  visualization. Prove absence instead of assuming an empty scene.
- Validate end-to-end binary map/projector/route ingestion with the actual vehicle's
  versions and time source, first in a representative simulator/replay. The ROS
  integration fixture supplies decoded map geometry directly.
- Validate native maneuver feasibility/steering factors in a dedicated shadow
  planner pipeline, without production planning/service endpoints.
- Extend oncoming/crossing generation to connected target sequences or automatic
  intersection selection if a single target lanelet is insufficient.
- Review DDS security/access control and domain allocation for the intended host.
  Keep loopback-only isolation; no external radio/infrastructure bridge is supported.
- Independently review any proposed actuation path. This task does not authorize
  enabling execute_actions, deployment profiles, pull-over execution or stop release.
