# Vehicle Test Panel: shared isolated-test architecture

Shadow mode is the default. The same frontend, mapped virtual EV generator, live
reader, visualization and logging serve every implemented test profile. No panel
component initializes localization, changes routes, engages Autoware, requests a
stop, releases a hold, or sends velocity/steering commands.

The next connection to an independently running yield node is described in
[the minimal observation delivery design](deployment/OBSERVATION_DELIVERY_DESIGN.md).
It is a transport-only proposal; simulator forwarding and vehicle delivery are not
implemented or enabled by these startup commands.

Physical-vehicle SHADOW tests (XM1) use a separate, isolated path: a subscribe-only
context relay, a passive coordinator in a localhost replica domain and dedicated
observation topics. See [VEHICLE_SHADOW_INTEGRATION.md](deployment/VEHICLE_SHADOW_INTEGRATION.md).
Active vehicle delivery remains disabled.

`vehicle_ev_classifier.yaml` was retired in cuip_v2x_emergency_yield 05ccd09; the commands
below use its successor `vehicle_in_lane_stop.yaml` (same classifier, lateral actions off).

## Observation-only controls and scenario behavior

The existing `vehicle_test_tools` panel already implements the observation-only
workflow. It is separate from `ev_test_tools`, the original automated simulation
panel. The observation panel reuses the mapped path utilities, SRM/BSM builders and
action message type. It never imports the automated runner or its reset/engage/
recovery commands. No additional frontend or generator is needed.

This GUI has a **Scenario selector** and **Start Virtual Emergency Vehicle**, rather
than the old simulator's individual a–g/p1–p4 buttons. Selecting a preset only fills
its parameters. Start reviews those parameters and sends a goal to the **test
generator action**; it never sends a destination/route goal to Autoware.

Start reads the current ego map-frame position, heading and speed, active route,
lanelet map and projector. It captures a bounded mapped ambulance path, validates
the spawn, then advances the ambulance along that path at the configured speed.
The ambulance is not respawned relative to ego on every update. Ego continues to
be read for relative measurements and validity checks. Synthetic SRM/BSM observations
and ambulance/path markers are published only on the isolated test domain.
The independent evaluator consumes these messages and reports hypothetical results;
it never launches or controls the production algorithm.

| Observation preset | Default spawn and ambulance motion | Difference from the automated simulator workflow |
|---|---|---|
| Behind | 375 m behind ego along its mapped route/predecessors; moves forward at 15 m/s | Observation analogue of a; no reset, engage or resume-confirm loop |
| Ahead | 300 m ahead on the current mapped route; forward at 5 m/s | Observation analogue of b; does not set an ego speed cap or enforce a following response |
| Stopped Ahead | 150 m ahead on the route; stationary from the first sample | Static observation analogue of c; no approach/stop/restart sequence or simulated traffic-light automation |
| Oncoming | Nearest point to 300 m ahead on an explicitly selected opposite-direction road lanelet; 15 m/s in that lanelet's direction | Observation analogue of d1; requires actual mapped geometry, not a fixed lateral displacement |
| Wrong Way | 300 m ahead on ego's mapped route; reverse route direction at 12 m/s | Observation analogue of d2; changes only ambulance heading/motion |
| Crossing | 80 m before the first detected conflict on an explicitly selected crossing road lanelet; forward at 10 m/s | Observation analogue of e; no hardcoded intersection IDs or automatic conflict-ETA mission setup |
| Roadside | 150 m ahead, 3.2 m right of route; stationary, response `stationary`, siren off, lightbar on | Static observation analogue of f1; spawn center must lie in a mapped shoulder and its footprint must not overlap a road polygon |
| Obstructing | 150 m ahead, 2.4 m right of route; stationary, response `stationary`, siren off, lightbar on | Static observation analogue of f2; mapped footprint must overlap the road; no operator-release action |
| Behind Shoulder | Listed preset: 750 m behind, 10 m/s | **Disabled**: independently verified shoulder/occupancy screening is absent |
| Behind No Shoulder | Listed preset: 250 m behind, 15 m/s | **Disabled**: absence of verified screening does not prove no eligible shoulder |

Gap is along the captured path, not a straight-line geographic radius. Crossing gap
is along the ambulance lane before the first geometric conflict. The lateral-offset
parameter changes only the synthetic ambulance position. Defaults are editable;
stationary presets require zero speed. A spawn outside mapped polygons, a missing
or unsuitable target lanelet, insufficient path length, invalid ego heading or
missing live context rejects Start. No localization/route correction is attempted.
The old g/p4 node-kill cases and p3 shoulder lifecycle are not observation presets.
No algorithm response or completion of a vehicle maneuver is asserted by a preset.

The default publication target is **10 Hz per enabled source** (`srm`, `bsm` or
`both`), with a configurable 1–50 Hz range. ROS/DDS and scheduler timing are best
effort; measured rate is distinct from the requested rate. Each sample uses the
existing builders' station ID, timestamp, position, heading and speed encoding.
The path ends are not extrapolated. Duration, applicable pass distance, leaving
mapped geometry, lost panel lease/evaluator/context or isolation failure also end
publication. A changed map/route/projector ends the scenario rather than changing
the mission. Engagement is not a prerequisite of this observation tool.

**Cancel Virtual Emergency Vehicle** cancels only the test action, stops future
samples, discards queued delayed messages and deletes the synthetic ambulance/path
markers. Live map/route/ego context markers remain. An already transmitted DDS
message may still arrive while cancellation completes. Cancel never clears an ego
velocity limit, changes operation mode, confirms resume, releases a safety hold or
kills/restarts an algorithm. **Clear Test Visualization** clears only synthetic
markers after the scenario has stopped. Autoware and any independently operated
algorithm remain under the vehicle operator's control.

## Observation-only startup on the current host

Start/localize Autoware, set its destination and engage it independently as desired.
Verify its actual live domain; these examples assume `0`. The tools read local DDS
data on that domain and use a distinct localhost-only test domain, `191`. They are
not commands for deploying to the Pacifica or connecting a remote vehicle.

Optional read-only preflight, using the same algorithm YAML as the backend:

```bash
/home/gazi/v2x_emergency_ws/vehicle_panel_ws/src/fake_srm_ws/tools/vehicle_test_panel/run_vehicle_test_preflight.sh \
  --live-domain 0 --shadow-domain 191 \
  --params-file /home/gazi/ev_pullover_ws/src/cuip_v2x_emergency_yield/config/vehicle_in_lane_stop.yaml \
  --allow-test-stations
```

Terminal 1 — shared generator and isolated evaluator only:

```bash
/home/gazi/v2x_emergency_ws/vehicle_panel_ws/src/fake_srm_ws/tools/vehicle_test_panel/run_vehicle_test_backend.sh \
  profile:=shadow live_domain:=0 shadow_domain:=191 \
  params_file:=/home/gazi/ev_pullover_ws/src/cuip_v2x_emergency_yield/config/vehicle_in_lane_stop.yaml \
  allow_test_stations:=true fault_profile:=none \
  log_root:=/home/gazi/v2x_emergency_ws/validation/vehicle_shadow_runs
```

Terminal 2 — existing observation-only GUI:

```bash
/home/gazi/v2x_emergency_ws/vehicle_panel_ws/src/fake_srm_ws/tools/vehicle_test_panel/run_vehicle_test_panel.sh \
  --live-domain 0 --shadow-domain 191
```

Terminal 3 — dedicated read-only RViz visualization:

```bash
/home/gazi/v2x_emergency_ws/vehicle_panel_ws/src/fake_srm_ws/tools/vehicle_test_panel/run_vehicle_test_rviz.sh
```

Keep the GUI profile at `shadow`, choose a scenario/target lanelet and review Start.
The allow-test-stations option affects only the isolated evaluator, not production
parameters. Shadow SRM and BSM topics are
`/v2x_vehicle_test/observations/srm` and `/v2x_vehicle_test/observations/bsm` in domain
191; nothing is delivered to `/v2x/srm` or `/v2x/bsm` on the live domain.

The existing **automated simulation** workflow is preserved unchanged under
`tools/ev_test_panel/run_backend.sh` and `run_panel.sh` (`ev_test_tools`). Its reset,
route, engagement, speed-cap, recovery and node-lifecycle automation still belong
to that separate simulator-only workflow. It is not the observation-only launcher.
Likewise, `simulation-validation` in the observation panel means another isolated
message delivery profile; it does not select the automated simulator runner.

## Operating profiles

| Profile | Message delivery | Vehicle interface |
|---|---|---|
| `shadow` (default) | `/v2x_vehicle_test/observations/{srm,bsm}` in the shadow domain | None |
| `simulation-validation` | `/v2x_vehicle_test/simulation/observations/{srm,bsm}` in the shadow domain | Isolated stand-in for the proposed active delivery contract |
| `active-closed-course` | Permanently disabled adapter; startup raises `PermissionError` | No publishers or control endpoints are created |

Profiles live in `src/vehicle_test_tools/config/`. Both executable argument parsers
and the launch description reject active vehicle delivery before initializing ROS.
The GUI can display/select the requested operating profile, but Start requires a
matching enabled backend profile. Selecting active mode disables Start. There are
no authorization checkboxes or configuration booleans capable of enabling it.

Profile documents have a fixed schema and delivery contract. Unknown authorization
fields, endpoint overrides, actuation flags and missing review requirements are
rejected. Direct backend/evaluator construction also refuses active mode before
constructing a ROS node. The GUI validates its selection against fresh backend
status when sending a request; selection never changes the backend's deployment
profile. Backend and evaluator continuously check each other's profile and algorithm
configuration. Running preflight checks both processes against the requested profile.

A future separately reviewed active workflow would leave normal Autoware startup,
localization, destination selection and engagement with the vehicle operator. The
shared panel would generate observations only; the independently operated emergency
yield algorithm would own the vehicle response. The active delivery adapter is not
implemented by this branch. Before implementing it, require explicit authorization,
a dedicated safety/deployment review, verified isolation from external V2X/radio
feeds, independent emergency-stop capability and closed-course preflight. The
checklist in the disabled profile is documentation, not an authorization mechanism.
Existing production deployment profiles are not edited or launched.

### Intended closed-course workflow after a separate review

1. The operator starts Autoware through its normal procedure.
2. The operator localizes the ego vehicle independently.
3. The operator sets the destination and engages autonomous driving independently.
4. The operator selects a virtual emergency vehicle scenario in this shared panel.
5. The shared generator produces synthetic SRM and/or BSM observations. Only a
   future, separately reviewed observation adapter could deliver them to the vehicle
   algorithm; this release refuses that adapter.
6. The existing emergency yield algorithm owns classification, decisions and the
   intended vehicle response. Panel Cancel stops synthetic publication; it is not a
   vehicle stop command or an emergency stop.

Before any future active deployment, a dedicated review must establish all five
requirements below. They are external evidence, not GUI controls or startup flags.
This release provides no mechanism to attest them or enable vehicle delivery.

| Requirement | Evidence required by the future deployment/safety review |
|---|---|
| Explicit authorization | Authorized operator, approved test scope and deployment version |
| External V2X isolation | Verified exclusion of radio, roadside, network and bridge inputs from the synthetic test path |
| Dedicated safety review | Reviewed observation adapter, integration boundaries and algorithm response expectations |
| Independent emergency stop | Independently verified stop capability that does not depend on the panel or generator |
| Closed-course preflight | Course access control, vehicle readiness, localization/route/engagement checks, stop checks and abort procedures |

Shadow-domain application checks and successful simulation tests do not satisfy
these future active-deployment requirements.

## Nodes, domains and message flow

```mermaid
flowchart TB
  subgraph LIVE["Live DDS domain: default 0"]
    AW[Existing Autoware]
    R[vehicle_test_live_reader: subscriptions only]
    AW -->|odometry, LaneletMapBin, projector, route, diagnostics| R
  end
  subgraph SHADOW["Shadow DDS domain: default 191; localhost only"]
    G[vehicle_test_backend: shared mapped EV generator]
    C["/v2x_vehicle_test/live/{odom,map,projector,route}"]
    O["Isolated SRM / BSM String topics"]
    E[vehicle_test_evaluator: separate executable/process]
    A[Production adapters, fusion, classifier, coordinator and YieldDecision]
    S["/v2x_vehicle_test/evaluation: hypothetical intents only"]
    UI[Shared Vehicle Test Panel]
    V[Dedicated RViz: map, ego, route, virtual EV and path]
    R -->|locked state inside backend process| G
    G -->|serialized ROS copies| C
    G -->|serialized synthetic observations| O
    C --> E
    O -->|ROS subscriptions only| E
    E --> A --> S
    S --> G
    UI -->|test action start/cancel; lease; marker clearing| G
    G -->|status| UI
    G -->|isolated display markers| V
  end
```

The evaluator never joins the live domain. It independently decodes copied binary
map messages and receives observations exclusively through ROS subscriptions. There
is no direct dictionary transfer, shared generator state, or evaluator invocation
from the generator process. Pure unit tests retain a ROS-free callable convenience;
neither operational executable calls that entry point.

The live reader has no surviving publishers, service clients or service servers.
The backend's outgoing endpoints are fixed test topics and its own test action /
visualization service. The evaluator publishes only `/v2x_vehicle_test/evaluation`
and has no service endpoints. All processes use Cyclone DDS, enforce
`ROS_LOCALHOST_ONLY=1`, clear their own `CYCLONEDDS_URI`, ignore ROS remap arguments,
and reject equal live/shadow domains. Graph checks reject unrelated shadow nodes,
bridges and topics outside the test namespace. This is application isolation, not
cryptographic DDS access control. Node-name impersonation is outside its guarantees.

### Fixed live inputs

| Topic | ROS message | Requested QoS |
|---|---|---|
| `/localization/kinematic_state` | `nav_msgs/msg/Odometry` | Best effort, volatile, depth 1 |
| `/map/vector_map` | `autoware_map_msgs/msg/LaneletMapBin` | Reliable, transient local, depth 1 |
| `/map/map_projector_info` | `autoware_map_msgs/msg/MapProjectorInfo` | Reliable, transient local, depth 1 |
| `/planning/mission_planning/route` | `autoware_planning_msgs/msg/LaneletRoute` | Reliable, transient local, depth 1 |

The backend republishes these four inputs only under `/v2x_vehicle_test/live/`,
with the same message types. Odometry is relayed on receipt. Map/projector/route
copies are latched. Production algorithm status, heartbeat, watchdog, velocity /
lateral requests and planning factors are separate subscription-only diagnostics;
they are not synthetic test responses and are not forwarded as command topics.

## Production configuration parity

Pass the exact production classifier YAML using `params_file:=...` (backend and
evaluator both load it independently). The loader supports `/**` and an explicit
node selector, by default `/emergency_yield`, including nested or dotted parameter
names. Node-specific values override wildcard values. Ambiguous selectors, duplicate
keys, wrong types and nonfinite values are rejected.

The configuration report in status, evaluation, preflight and run logs contains:

- The resolved YAML path and SHA-256 of the exact bytes loaded.
- Every applied parameter and every parameter filled from production defaults.
- Every supplied unsupported parameter, its value and why it is not applied.
- Explicit shadow safety overrides and unsupported lifecycle behavior.

Classifier, source selection/fusion, clock/latency/age limits, track settling,
relevance, follow/Move Over, in-lane/oncoming/crossing triggers and in-lane
`YieldDecision` configuration use the production parameter mapping. A regression
compares the constructed objects with the actual production mixin's configuration
builder. Production feature gates and monitored station IDs remain effective.
For example, the vehicle profile keeps Move Over/oncoming/crossing disabled.

The panel uses reserved station IDs `0xF0000000..0xFFFFFFFF`. If the production YAML
allows only station 19, Start is rejected. `allow_test_stations:=true` explicitly
extends that allowlist to reserved synthetic IDs; the extension is reported. It
does not alter the YAML or production node's station list.

Safety differences: execution is always false, endpoint names are fixed isolated
interfaces, ROS simulation time is not used, and autonomous readiness is explicitly
hypothetical for manual drives. Physical stop acceptance and resume readiness stay
false. No success of a physical stop/return is fabricated. Native shoulder planning,
stop adoption, watchdog actuation, SRM-timeout release grants, re-trigger suppression,
right-bias actuation and native steering factors are not emulated. Their parameters
are reported rather than silently treated as equivalent. Classifier-disabled legacy
distance-only operation is reported as unavailable. YAML parity does not attest the
live production node's runtime parameter overrides; no parameter services are called.

Omitting `params_file` retains the old demonstration defaults and reports
`configured=false`; this is not a production-parity run. Use an explicit file for
reviewed testing. The fixed live input names must exist; YAML topic overrides are
reported as unapplied.

## Message-path fidelity and fault validation

The generator reuses the existing SRM/BSM builders and J2735-style JSON schema in
`std_msgs/msg/String`. Publishers reuse the original generator's `srm_qos()`:
best effort, volatile, keep last, depth 1. Both evaluator subscriptions match the
production classifier: best effort, volatile, keep last, depth 20.

The evaluator uses the production `read_srm` / `read_bsm`, J2735 position preference,
station filtering, BSM emergency-activity rule, alternative SRM position validation,
clock and age validation, `EvCoordinator` fusion/classification/arbitration and
`YieldDecision`. The ROS callback wrappers are isolated replacements; the production
ROS node is never instantiated because it creates control publishers/clients.

The launch argument `fault_profile` selects deterministic test-only transport faults:

| Value | Behavior |
|---|---|
| `none` | Unmodified messages |
| `packet-loss` | Drop every third generated sample per source |
| `delayed` | Queue messages for 150 ms, retaining their original source timestamp |
| `stale` | Timestamp observations 2 seconds in the past |
| `duplicates` | Send each payload twice, 20 ms apart, with unchanged message count/time |
| `malformed` | Replace every third sample with invalid JSON |
| `source-switching` | Suppress BSM during elapsed seconds 2–4 while SRM continues |

Set scenario output to SRM-only, BSM-only or both in the same GUI. Delayed samples
are cleared on cancellation, completion or failure. Transport counters in status
are backend-lifetime counters; accepted/rejected/ignored counters in evaluation are
per scenario. Faults are never applied to the live data reader. Their expected
results depend on the loaded production thresholds; the stale profile need not be
rejected if the operator deliberately configures a larger maximum source age.

The action waits for the independent evaluator's session acknowledgement before
publishing. Its configuration and profile must match the backend. Missing/stale
context, evaluator loss, graph contamination, route/map changes or panel-lease loss
stop publication. Evaluation results are asynchronous; generator logs can contain
the preceding evaluator tick. Counts and receipt ages expose this latency.

## RViz and manual drives

The dedicated viewer shows decoded lanelet boundaries in gray, the preferred route
in cyan, ego pose/heading in green, and the synthetic vehicle and captured trajectory
in magenta, all in `map`. Map/route markers are latched on a separate test topic;
clearing synthetic markers cannot clear live context. No TF, perception, routing or
planner command is generated. Geometry is horizontal at an ego-derived reference
altitude; this is not a 3D road surface or a planned maneuver trajectory.

Manual driving is supported while localization stays valid and an active route is
available. No engagement is required by this tool. Wall-clock map-frame odometry
must be received within 0.5 s and stamped within 1 s (future tolerance 0.2 s).
Map/projector/route changes terminate the captured scenario. Only
TransverseMercator/WGS84 projection is supported.

Eight presets require valid mapped geometry. Oncoming/crossing require an explicit
single target lanelet. Path ends are never extrapolated. The two behind-with /
without-eligible-shoulder presets remain disabled in both GUI and backend: fresh
occupancy, vehicle/planner limits and complete independently validated shoulder
eligibility screening are absent. A polygon does not prove availability, and missing
screening does not prove that no eligible shoulder exists.

## Reproducible build and later startup

This branch has not been pushed or deployed. Resolve the source pins in
`deployment/dependencies.json`, `deployment/autoware-underlay.repos` and
`deployment/DEPLOYMENT_LOCK.md` before transferring anything. Rebuild on the target;
never copy a worktree `.git` pointer or a symlink-install directory between hosts.
The existing Autoware installation remains independently managed. No unrelated
local planner modifications are required or copied by this workflow.

With the documented paths and dependency workspaces already built:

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

The following are instructions for a later reviewed shadow session, not permission
to deploy now. Autoware must already be running and its actual DDS domain verified.
Run the read-only preflight first (substitute that domain if it is not 0):

```bash
/home/gazi/v2x_emergency_ws/vehicle_panel_ws/src/fake_srm_ws/tools/vehicle_test_panel/run_vehicle_test_preflight.sh \
  --live-domain 0 --shadow-domain 191 --timeout 5 \
  --params-file /home/gazi/ev_pullover_ws/src/cuip_v2x_emergency_yield/config/vehicle_in_lane_stop.yaml \
  --allow-test-stations
```

Exit 0 means the implemented checks passed; exit 1 means a required check failed.
The JSON reports PASS/FAIL/WARN for actual domain contexts, RMW/local transport,
DDS discovery, required publishers/types/QoS, localization age, actual binary map
decoding, route connectivity, projector support and shadow graph isolation. QoS
uses discovered endpoint settings; unresolved defaults are WARN, not claimed as
verified compatibility. Unsupported configuration is visible as WARN.
This is not an active-test safety authorization or emergency-stop certification.

Backend/evaluator terminal (launch starts two independent processes):

```bash
/home/gazi/v2x_emergency_ws/vehicle_panel_ws/src/fake_srm_ws/tools/vehicle_test_panel/run_vehicle_test_backend.sh \
  profile:=shadow live_domain:=0 shadow_domain:=191 \
  params_file:=/home/gazi/ev_pullover_ws/src/cuip_v2x_emergency_yield/config/vehicle_in_lane_stop.yaml \
  allow_test_stations:=true fault_profile:=none \
  log_root:=/home/gazi/v2x_emergency_ws/validation/vehicle_shadow_runs
```

Repeat preflight with `--expect-running` to check fresh backend/evaluator reports,
matching configuration/profile and observation publisher/subscriber type/QoS.
The GUI and optional viewer run in separate terminals:

```bash
/home/gazi/v2x_emergency_ws/vehicle_panel_ws/src/fake_srm_ws/tools/vehicle_test_panel/run_vehicle_test_panel.sh \
  --live-domain 0 --shadow-domain 191
```

```bash
/home/gazi/v2x_emergency_ws/vehicle_panel_ws/src/fake_srm_ws/tools/vehicle_test_panel/run_vehicle_test_rviz.sh
```

For isolated simulation validation, use a wall-clock fixture/replay or independently
started simulator and `profile:=simulation-validation`; select that profile in the
same GUI. All observation endpoints remain in the shadow namespace/domain. This
validates message processing and hypothetical intents, not physical or simulated
ego maneuver completion. The automated suite supplies its own isolated live fixture;
do not connect that fixture to production or run it on the production domain.

Use `VEHICLE_TEST_SHADOW_DOMAIN` for a different RViz domain and matching explicit
backend/panel arguments. Do not load the original simulation RViz configuration,
start the original generator, add a domain bridge, or run the original simulation
panel against this environment.

Cancel the virtual EV, wait for completion, close the GUI, stop the backend launch
(which also stops its evaluator), then close the dedicated viewer. Autoware remains
under its operator's control. No production hold is released. Logs contain scenario
configuration, configuration hash/report, operating profile, fault selection, domains,
kinematic samples, asynchronous evaluation and terminal reasons.

## Regression commands

```bash
source /home/gazi/v2x_emergency_ws/vehicle_panel_ws/src/fake_srm_ws/tools/vehicle_test_panel/env.sh
export ROS_LOG_DIR=/tmp/vehicle_test_ros_logs QT_QPA_PLATFORM=offscreen
cd /home/gazi/v2x_emergency_ws/vehicle_panel_ws/src/fake_srm_ws
python3 -m pytest -q src/vehicle_test_tools/test
```

DDS tests need localhost networking. They use explicit fixture domains 180–215,
216 and 224/225, not production. They start only test processes and a read-only
Autoware map loader on domain 216. See `VEHICLE_TEST_RESULTS.md` for the recorded
checks and remaining limitations.
