# Vehicle Test Panel fidelity and shared-profile validation

## Observation-only review — 2026-12-08

The existing panel already met the requested observation-only behavior. This review
added tests and operator documentation; it did not change runtime behavior or add
another GUI/generator. The automated `ev_test_tools` panel remains unchanged and
separate. The broader active-integration design draft was set aside from this scope.

- **156 tests passed**, zero failures/errors/skips; three existing lanelet converter warnings.
- All eight enabled presets tested in SRM-only, BSM-only and combined formats:
  mapped spawn, heading, one-second motion with independently moving ego, decoded
  position/speed/heading/time/station and BSM emergency-activity fields.
- Deterministic scheduler checks at 1, 5, 10, 20 and 50 Hz: no catch-up bursts and
  no publication after cancellation.
- Independent ROS processes measured **9.491–9.569 Hz** per received source for the
  default 10 Hz target across both isolated profiles. This is measured best-effort
  localhost delivery, not a hard real-time guarantee. Decoded travel over source
  time confirmed the configured 15 m/s ambulance speed in the ROS fixture.
- Actual action cancellation in both profiles stopped further received samples and
  deleted synthetic markers while map/ego context remained available. Existing
  tests cover delayed-queue clearing, lease loss and disconnected/evaluator failure.
- No live-domain panel publishers or forbidden service calls; ego velocity/clear,
  operation-mode, resume and recovery interfaces included in the negative checks.
- All 15 runtime/config hashes from the accepted baseline matched. Algorithm
  repository heads, production profile bytes and freeze refs remained unchanged.

Evidence: `/home/gazi/v2x_emergency_ws/validation/vehicle_observation_only_20261208/`
(`panel.xml`, `panel.log`, `measurements.json`, `summary.json`). Portable copies of
the test report, log and measurements are in `deployment/observation-validation/`.
The prior successful package build remains applicable: this narrowed pass changes
tests/documentation only. No physical delivery, vehicle deployment or push occurred.
See the observation-only startup and complete preset table in `VEHICLE_TEST_GUIDE.md`.

## Operating-mode hardening — 2026-12-08

Current uncommitted follow-up validation:

| Check | Result |
|---|---|
| Targeted `vehicle_test_tools` colcon build | PASS |
| Complete panel suite | **127 passed**, zero failures/errors/skips; three existing lanelet converter warnings |
| Independent-process delivery matrix | **18 cases passed**: SRM-only, BSM-only, combined and all six fault profiles in both shadow and simulation-validation |
| Profile and constructor guards | Fixed delivery/schema validation, disabled active factory, refusal before ROS node creation, client/profile mismatch and runtime configuration mismatch checks passed |
| Isolation and evaluator loss | No live-domain panel outputs or forbidden service calls; loss of evaluator stops publication in both profiles |
| Installed active-profile launch | Expected exit 1; refused before backend/evaluator processes start |
| Production profile preservation | SHA-256 unchanged: `75c60f86c33522a698bccb183cbc0cee49a84c428681709802e042929defab94` for workspace `src/cuip_v2x_emergency_yield/config/vehicle_ev_classifier.yaml` |

Evidence: `/home/gazi/v2x_emergency_ws/validation/vehicle_test_modes_20261208/`.
Use `panel_final.xml`, `panel_final.log`, `build.log`,
`active_launch_refusal.log` and `summary.json` for this follow-up. Earlier files in
that directory retain the sandbox networking failure and the interrupted run that
exposed an outdated fixture-domain allowlist; they are not the final result.
The final DDS run used localhost fixture domains 180–215, 216 and 224/225.

Shadow remains the default. The frontend, generator, live reader, visualization and
logging are shared. The active adapter is disabled, and simulation results cover
message processing and hypothetical algorithm intents only. No vehicle deployment,
physical actuation, production-profile modification, commit or push was performed.
The workflow and external authorization/isolation/safety-review/emergency-stop/
closed-course requirements are documented in `VEHICLE_TEST_GUIDE.md`.

## Previous fidelity validation — 2026-12-07

Branch: `feature/vehicle-test-panel`.
Implementation: `fd2e3fbed442d3d601cbf37a42f4f51251f4b330`.
Worktree: `/home/gazi/v2x_emergency_ws/vehicle_panel_ws/src/fake_srm_ws`.
Documentation/dependency-lock commits may follow the implementation commit.

No push, real-vehicle deployment, production-profile edit, map change, actuation
interface enablement, freeze-tag movement or production branch update occurred.
The two shoulder-dependent presets remain disabled.

## Completed checks

| Check | Result |
|---|---|
| Targeted `vehicle_test_tools` colcon build | PASS |
| Complete current vehicle-panel pytest suite | **90 passed**, zero failures/errors/skips |
| Existing generator and simulation-panel tests | **107 passed**, zero failures/errors/skips |
| Existing algorithm tests | **1,841 unique cases passed**, zero failures/errors/skips in completed cases; split as described below |
| Production configuration mapping | Objects match the actual production mixin's configuration builder |
| Independent ROS process integration | Generator, evaluator and live fixture use separate processes; actual binary map serialization/decoding |
| SRM-only / BSM-only / combined | Parsing, fusion, classification and in-lane hypothetical decision verified |
| Packet loss / delay / stale / duplicate / malformed / source switching | Expected delivery/acceptance/rejection/source-selection behavior verified |
| Source switching | BSM → SRM during BSM loss → BSM after recovery |
| Evaluator loss | Generator aborts and stops publication; queued data does not continue |
| Preflight positive case | Required data/types/QoS, decoding, matching configuration and independent evaluator verified |
| Preflight negative case | Wrong type, incompatible QoS, stale localization, unavailable context and unexpected bridge rejected |
| Installed launch smoke | Separate backend/evaluator processes; empty test domain remains locked; shutdown verified |
| Installed active-profile launch | Refused before creating child processes |
| Dedicated RViz | Updated configuration starts under a virtual display |
| Visualization data | Actual ROS marker topics contain live map, route and ego context; synthetic markers stay separate |
| GUI | Shared profile selection; active Start disabled; original controls and disconnected lock retained |
| Runtime source lock | All 50 pinned dependency source/YAML hashes matched |

Total: **2,038 passing cases** across the three suites. This is not a vehicle
certification or evidence of successful physical maneuver execution.

The algorithm run was interrupted when the operator asked work to stop. Its XML
contains 1,832 named completed cases plus an empty interruption placeholder. On
resumption, collection identified exactly nine unfinished cases. Those nine passed
in a targeted run. The union of named case IDs was verified against all 1,841
collected IDs, with no duplicates or omissions. This is not claimed as a single
uninterrupted full run.

## Evidence

Authoritative current evidence:
`/home/gazi/v2x_emergency_ws/validation/vehicle_test_fidelity_20261207/`

- `vehicle_final.xml`, `vehicle_final.log`: final 90-case vehicle-panel run.
- `original_panel_generator.xml`, `.log`: 107 original cases.
- `algorithm.xml`, `algorithm.log`: interrupted algorithm run; completed cases only.
- `algorithm_collection.txt`, `algorithm_remaining.txt`: complete collection and exact unfinished IDs.
- `algorithm_remaining.xml`, `.log`: nine remaining cases, all passed.
- `build.log`: targeted package build output.
- `installed_launch.log`, `active_refusal.log`, `rviz_smoke.log`: installed smoke checks.

`deployment/validation-summary.json` records the verified totals and implementation
commit. Earlier exploratory XML/logs remain in the evidence directory, including a
pre-final vehicle run with a fixture timing failure; they are not the final result.
The old `vehicle_panel_ws/build/vehicle_test_tools/pytest.xml` records the previous
66-case implementation and is not authoritative for the expanded suite.

DDS tests used explicit localhost fixture domains, never the production domain:
128 for the algorithm/original panel; 192–211 for independent process cases;
210/211 for the retained boundary fixture; 216 for the read-only map loader;
224/225 for negative preflight; 212/213 for installed launch; 215 for RViz.
The virtual-display smoke ended by shutting down its own viewer/X server.

The final suite emits three existing Boost.Python converter-registration warnings
while loading lanelet geometry bindings. They did not cause test failures. No
hardware, radio, external infrastructure or Pacifica test was performed.

## Isolation and fidelity boundaries

The independent evaluator receives SRM/BSM only through ROS subscriptions. It uses
the production builders' JSON schema and message types, production subscriber QoS,
adapters, activity/station validation, source clock/age policy, fusion, classifier,
coordinator and in-lane `YieldDecision`. The ROS callback wrappers are isolated
replacements; constructing the production ROS node would create control endpoints.
The generator never calls an evaluator with dictionaries or shared EV state.

The live reader and preflight inspector have no surviving publishers, service
clients or service servers. The backend/evaluator expose only fixed test-domain
interfaces. Tests monitor live-domain outputs and expose tripwire services; no
production output or service call occurs. Creating production publishers or clients
through the guarded APIs raises `PermissionError`.

The shared active-contract simulation profile uses separate namespaced test topics.
The real active delivery adapter always raises `PermissionError`; neither a GUI
selection nor profile-file booleans can authorize it. Testing does not validate a
future vehicle delivery adapter, independent emergency stop or closed-course safety.

## Remaining limitations

- Actual Pacifica domain allocation, DDS discovery, localization time source and
  live map/projector/route versions still require preflight on that computer.
  Unlike the earlier decoded-only fixture, current tests exercise actual
  `LaneletMapBin` serialization and decoding, but only with a representative map.
- Production YAML is loaded and hashed; live ROS parameter overrides are not read.
  Unsupported parameters and safety differences are reported explicitly.
- Native shoulder maneuver feasibility, occupancy screening, stop adoption,
  watchdog actuation, SRM-timeout release grants, re-trigger suppression and native
  steering-factor output are not emulated. No successful stop/hold/return/resume
  is fabricated. Both shoulder presets remain blocked.
- Only wall-clock, map-frame odometry and TransverseMercator/WGS84 are supported.
  Map/route visualization is horizontal at an ego-derived reference altitude.
- Oncoming/crossing require a suitable explicit target lanelet; no automatic
  intersection selection or map-end extrapolation is added.
- Evaluation is asynchronous. Generator logs can contain the previous evaluator
  tick; receipt ages and message counts distinguish generated from received data.
- DDS domain/loopback/name checks are application isolation, not cryptographic DDS
  security against an impersonating participant.
- The dependency lock covers panel/algorithm/interface requirements, not the entire
  pre-existing vehicle Autoware build or its unrelated local modifications.
- Active vehicle testing remains disabled pending explicit authorization, separate
  deployment/safety review, verified external V2X isolation, independent emergency
  stop and closed-course preflight.

See `VEHICLE_TEST_GUIDE.md` for architecture, exact commands and data flow, and
`deployment/DEPLOYMENT_LOCK.md` for repository pins and future publication needs.
