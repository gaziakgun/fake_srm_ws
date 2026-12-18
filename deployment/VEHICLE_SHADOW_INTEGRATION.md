# Physical-vehicle SHADOW test integration (XM1)

Status: implemented and validated on the development machine only (2026-12-11). Nothing in
this document has run on XM1. This is a SHADOW-only, stationary test procedure. It does
not authorize an active test, and active physical-vehicle delivery stays disabled
(`delivery.py`: `ActiveVehicleDelivery` always raises `PermissionError`).

Purpose: let the existing virtual ambulance generator, GUI, scenario engine, SRM/BSM
builders and visualization drive an independently running **passive SHADOW** Emergency Yield
coordinator (`cuip_v2x_emergency_yield` 638e278; DEPLOYMENT_LOCK.md). The coordinator sees XM1's real context
(pose, route, map, operation mode, stop gate), while no synthetic observation, diagnostic or
command can reach XM1's operational ROS graph.

## Architecture: three DDS domains, one one-way pipe

```
 VEHICLE domain 5 (XM1, unchanged DDS settings)      REPLICA domain 192 (localhost)          SHADOW domain 191 (localhost)
 ┌─────────────────────────────┐                    ┌──────────────────────────────────┐    ┌───────────────────────────┐
 │ Autoware (unchanged)        │                    │ vehicle_test_context_mirror      │    │ generator backend         │
 │   context topics ──► TAP    │── OS pipe (one ──► │   republishes the 8 context      │    │ evaluator, GUI panel, RViz│
 │   (_vehicle_test_context_   │   way, bytes)      │   topics + relay_status          │    │                           │
 │    tap_<pid>: 8 subscriptions│                   │ emergency_yield + supervisor     │◄───│ backend's sink publishes  │
 │    only; no publisher,      │                    │   (SHADOW, pinned test input)    │    │ synthetic SRM/BSM to the  │
 │    client, service, rosout, │                    │ backend live reader + sink       │    │ dedicated replica topics  │
 │    or parameter event)      │                    │ /diagnostics stays here          │    │                           │
 └─────────────────────────────┘                    └──────────────────────────────────┘    └───────────────────────────┘
```

* **VEHICLE (5)**: only the tap joins, with the operator shell's unmodified
  `ROS_DOMAIN_ID`, `RMW_IMPLEMENTATION`, `ROS_LOCALHOST_ONLY` and `CYCLONEDDS_URI`. It
  subscribes to exactly `CONTEXT` in `vehicle_shadow.py`: odometry, trajectory, route, vector
  map, projector, operation-mode state, routing state, `is_stopped`.
* **REPLICA (192)**: localhost only, no custom DDS file. It contains no Autoware. The context
  appears under its original names, so the coordinator runs unchanged and its graph checks
  (exactly one RELIABLE+TRANSIENT_LOCAL publisher per state topic) hold.
* **SHADOW (191)**: the existing panel stack, unchanged.
* No DDS entity is in two domains. The only cross-domain link is the tap's stdout pipe into
  the mirror's stdin; the tap never reads anything.
* `is_stopped` is relayed only while the tap trusts the vehicle's command gate. See
  [Gate identity across the relay](#gate-identity-across-the-relay-h2-s2-2026-12-18).

Synthetic observations exist only on
`/v2x_vehicle_test/vehicle_shadow/observations/{srm,bsm}` in the replica domain and on the
generator topics in the shadow domain. They never exist on `/v2x/srm` or `/v2x/bsm`, nor in
domain 5. They carry the reserved synthetic station `0xF0000001` (4026531841), from the reserved
range `0xF0000000..0xFFFFFFFF`.

## Fail-closed gates

| Gate | Where | Refuses when |
|---|---|---|
| Domains | `vehicle_shadow.domains`, every entry point | vehicle, replica and shadow not all distinct; replica or shadow < 128 |
| Relay supervisor | `vehicle_context_relay.main` | shell `ROS_DOMAIN_ID` ≠ `--vehicle-domain` (the environment is never edited); replica or shadow test domain already has a node (startup probe, localhost, no custom DDS file) |
| Test-domain environment | `test_domain_env`, launches, backend/evaluator/panel `main()` | every replica/shadow process drops `CYCLONEDDS_URI` and sets `ROS_LOCALHOST_ONLY=1`; the coordinator launch refuses outright if the file is set |
| One-way pipe | supervisor `Popen` | tap `stdin=/dev/null`, mirror `stdout=/dev/null`; the tap never reads; the mirror refuses subscriptions |
| Tap | `run_tap`, `PassiveNode` | any own publisher/client/service appears; a second tap exists; pipe breaks → exit 3 |
| Mirror | `run_mirror` | not replica domain / not localhost / custom DDS file; corrupt frame (also a pre-S2 `EYR1` peer, or `is_stopped` outside a gate-session frame); tap status stale > 1.5 s or tap error → `ok:false`; EOF → exit 4 |
| Gate identity (S2) | `gate_identity.GateTap` / `GateMirror` | the vehicle domain does not show exactly one RELIABLE + TRANSIENT_LOCAL `IsStopped` publisher with a non-zero GID; a publisher change; a sample whose receipt-time graph disagrees; tap or mirror stall; stale tap gate state (> 1.2 s); any relay error → the replica `is_stopped` publisher is withdrawn |
| Supervisor | `vehicle_context_relay.main` | either child exits → stops the other, exits 1 |
| Test input | `verify_test_input` (launches, backend) | installed `vehicle_shadow.yaml` sha256 ≠ `c4ce3b58…0206` (05ccd09); test input differs from it beyond `srm_topic`, `bsm_topic`, `station_id`, `monitored_station_ids`; not shadow/`execute_actions: false`; reads `/v2x/srm`/`/v2x/bsm` |
| Coordinator launch | `vehicle_shadow_coordinator.launch.py` | not replica domain, localhost, no URI; no `vehicle_model`. Forces `execute_actions:=false deployment_profile:=shadow authorize_active:=''`, pull-over off |
| Per message | `VehicleShadowDelivery.check` (0.2 s cache) + inherited `SimulatorDelivery.receive` | see below |

Before forwarding **each** synthetic message, the delivery requires all of the following. If
any fails, the message is dropped and new goals are refused:

1. The relay status is fresh (≤ 1 s), `ok`, and reports the expected vehicle and replica
   domains.
2. The replica graph (`replica_graph_error`) has exactly one each of `emergency_yield`,
   `emergency_yield_supervisor`, the mirror, the sink and the live reader. The only other
   nodes allowed are `launch_ros_*` and `_ros2cli_*` observers. In addition:
   * each node publishes only its allow-listed topics. The one exception added for
     cuip_v2x_emergency_yield ≥ 48912c7 (yield 7bccd21) is the coordinator's latched
     `/v2x/emergency_yield/faults`. It is allowed only for `emergency_yield`, only as exactly one
     `std_msgs/msg/String` publisher, and it may be absent (638e278). No other node or topic
     gains an exception;
   * no node holds a service client;
   * no vehicle-control service or publisher exists;
   * nothing uses `/v2x/srm` or `/v2x/bsm`;
   * every context topic has exactly the mirror as its publisher (a withdrawn `is_stopped`
     refuses, with the reason "Vehicle gate state withdrawn by the context relay");
   * each dedicated observation topic has exactly the sink as publisher and exactly
     `emergency_yield` as subscriber.
3. The coordinator reports `execution_mode`/`deployment_profile` `shadow`,
   `execute_actions: false`, `action_authority.granted == []` and `violation_count == 0`, with
   its BSM input on the dedicated topic, in a status at most 1 s old. Its heartbeat is also at
   most 1 s old.
4. The generator source topics have exactly the backend as their publisher.
5. The message passes the inherited `receive` checks:
   * current session and RUNNING state, so cancel and completion stop forwarding;
   * bound reserved station;
   * source timestamp within the session, ≤ 1 s old and not in the future;
   * the payload is forwarded byte for byte.

Neither the panel nor the coordinator can send vehicle control requests:

* The panel stack has no client or control publisher in any domain. `Backend.create_publisher`
  allows only its own `/v2x_vehicle_test/...` topics; the sink and tap override and refuse
  `create_client` and `create_service`.
* The coordinator has `ActionAuthority` with no grants in shadow. In addition, it runs in a
  domain where no vehicle interface exists, and the gates above refuse if one appears.

## `/diagnostics` and the operational MRM

* **What the watchdog sends.** The watchdog supervisor publishes
  `cuip_v2x_emergency_yield: yield node watchdog` (`hardware_id cuip_v2x_emergency_yield`). It
  uses ERROR level while alarmed, for example when the yield node heartbeat is lost. In shadow
  the alarm text reads `ALARM (no stop, execute_actions false) ...`.
* **In this integration that output never reaches domain 5.** The supervisor runs in the
  replica domain, and nothing bridges it. Validated: after killing the shadow yield node, the
  replica received the ERROR status and the vehicle-domain watcher received 0 `/diagnostics`
  messages. Nothing operational is suppressed or modified: Autoware's own diagnostics are
  untouched.
* **Development reference (`autoware_launch` 78b135d).**
  * `autoware_diagnostic_graph_aggregator` routes names absent from its graph configuration to
    `unknown_diags` (`~/unknowns`), which do not affect operation-mode availability.
  * `component_state_monitor` watches only its configured names.
  * No graph YAML names `emergency_yield` or `v2x`.
* **XM1 runs `autoware_launch` 6a96351.** Check it read-only (step 0.3 below). This matters only
  if a coordinator is ever started in domain 5, for example by the stage B
  `vehicle.launch.py` procedure. That is not this procedure.

## `is_stopped` with a zero stamp (inspection evidence)

* **What the inspection saw.** XM1's `/control/vehicle_cmd_gate/is_stopped` showed a zero
  timestamp.
* **Why.** In `autoware_vehicle_cmd_gate/src/moderate_stop_interface.cpp`, the constructor
  publishes the initial `stop_state_` latched without setting its stamp. Later messages are
  stamped (`node_->now()`) only by `update_stop_state`, when a `set_stop` request changes the
  requester map. A zero stamp therefore means no moderate-stop request has reached the gate
  since it started. That is the expected idle state, not a fault.
* **Effect on the coordinator.** It uses only `data` and `requested_sources` from this message
  (`adapter.observe`), never its stamp.
* **Effect on the relay.** The relay forwards the message unchanged; the integration test
  publishes exactly such a zero-stamp message.

During the test, `requested_sources` must never contain `cuip_v2x_emergency_yield`, and the
stamp must stay zero unless some other, operational source sets a stop.

## Gate identity across the relay (H2 S2, 2026-12-18)

The replica copy of `/control/vehicle_cmd_gate/is_stopped` is stop-ownership evidence for the
coordinator and supervisor. They trust it only from exactly one RELIABLE + TRANSIENT_LOCAL
publisher with a non-zero GID, and treat a publisher change as a new gate session (yield
7bccd21). In the replica, that publisher is always the mirror. Before S2, a duplicate, replaced or
restarted gate in the vehicle domain was therefore invisible to those checks: in the 2dbcc68
contrast run, a foreign publisher's sample reached the replica on the unchanged mirror publisher,
and the 7bccd21 supervisor accepted it as trusted gate state.

S2 (`gate_identity.py`) checks the real gate's identity where it is visible, in the vehicle
domain, and reproduces it in the replica as publisher lifetime:

* **Tap.** The gate is trusted only while the vehicle graph shows exactly one `is_stopped`
  publisher that has:
  * the type `tier4_control_msgs/msg/IsStopped`;
  * RELIABLE + TRANSIENT_LOCAL QoS;
  * a non-zero GID.

  The tap checks this every loop (≤ 50 ms) and again at every received sample. Each time trust is
  established, a new **session** starts with a **new reader**: the tap recreates its `is_stopped`
  subscription. A session-S sample therefore comes only from a reader created after the tap saw
  exactly that one publisher. Samples from older readers are dropped, including samples queued
  from a publisher that has since vanished. Trust ends on any of:
  * a change of count, GID, QoS or type;
  * a receipt-time graph mismatch;
  * a tap stall (> 1 s), or a pipe writer blocked for > 1 s.

  The tap is still subscribe-only: it holds no publisher, client or service.
* **Pipe.** Frames `GATE` (trust state) and `GATE_DATA` (session number + serialized sample) are
  in pipe order with the data. The magic is now `EYR2`, so a mixed old/new relay refuses.
* **Mirror.** It holds no `is_stopped` publisher until a trusted session arrives. Each new
  session gets a **new** publisher (new GID), so the replica writers see "replaced" and
  re-verify. The mirror publishes only that session's samples. It **withdraws** the publisher
  (the replica writers see "disappeared" and mark the gate state unknown) on any of:
  * untrusted tap state;
  * tap gate state older than 1.2 s;
  * its own stall (> 1 s);
  * any relay error.

  A closed session never reopens, and the mirror never re-sends a stored sample: only a newer tap
  session restores the gate state.
* **Status.** `relay_status` adds `gate_trusted` and `gate_trust`, which carries the session, the
  vehicle GID, the reason, the counters and the tap's view. `ok` keeps its meaning (relay
  integrity). While the gate state is withdrawn, the delivery refuses with "Vehicle gate state
  withdrawn by the context relay".
* **Unchanged.** The other seven context topics are relayed exactly as before. The shadow and
  hypothetical procedures and their checks are unchanged, apart from the stricter gate rule
  above.

**Residual: F6 stays OPEN.** rclpy on Humble gives no per-message publisher GID. Attributing a
sample to a session relies on the DDS graph and reader matching being consistent: a reader created
after a publisher has left the graph cannot match it. That narrows the window to one property of
the DDS implementation. It is not a per-message proof. A gate session change during an H2 run
remains an abort condition.

**Operational facts (development machine, Cyclone DDS, localhost).**
* A SIGKILLed tap stays in the vehicle-domain graph for about 9.5 s (DDS lease). It has
  subscriptions only.
* After a relay interruption, the replica stack must be stopped before the relay restarts: the
  relay's startup probe refuses an occupied replica domain.

## XM1 paths

| Item | Path |
|---|---|
| Autoware workspace (existing installation, unchanged configuration) | `/home/cav/autoware` |
| Emergency Yield repository (638e278) | `/home/cav/autoware/src/external/cuip_v2x_emergency_yield` |
| Test panel repository (this repository) | `/home/cav/autoware/src/external/fake_srm_ws` |
| Install space for all of the above | `/home/cav/autoware/install` |
| Operator scripts | `/home/cav/autoware/src/external/fake_srm_ws/tools/vehicle_test_panel` |
| Session logs (backend) | `~/vehicle_shadow_runs` |

There is no separate panel workspace. Every terminal in this procedure uses exactly this
environment. Nothing else is exported; the scripts set the test domains for their own
processes only.

```bash
source /opt/ros/humble/setup.bash
source /home/cav/autoware/install/setup.bash
T=/home/cav/autoware/src/external/fake_srm_ws/tools/vehicle_test_panel
```

## Installation on XM1 (operator steps)

Do this with the vehicle parked, preferably while Autoware is not running, because the build
uses CPU. **Never run `colcon test` on XM1**: its tests start coordinators. All validation is
done on the development machine (below).

### I.1 Read-only source checks

```bash
cd /home/cav/autoware/src/external/cuip_v2x_emergency_yield
git rev-parse HEAD                    # 638e2787fa2a279c6661618f8189bae4f30c600a
git status --short                    # empty
cd /home/cav/autoware/src/external/fake_srm_ws
git fetch origin feature/vehicle-shadow-integration
git checkout --detach <REVIEWED_PANEL_COMMIT>
git status --short                    # empty
sha256sum src/vehicle_test_tools/config/vehicle_shadow_test_input.yaml src/vehicle_test_tools/config/vehicle_shadow_hypothetical_test_input.yaml
#   5495497b0080039ab5e4bbf68a353eaa29769886d6e4f1bc3f68256f69873c88
#   c51836f1e873d8a4fa0bcc2db0d3369c7d6d86216f88b834053ee42213556548
cd /home/cav/autoware/src/external/cuip_v2x_emergency_yield
sha256sum --check --quiet /home/cav/autoware/src/external/fake_srm_ws/deployment/vehicle-shadow-yield-source.sha256 && echo SOURCES-OK
sha256sum /home/cav/autoware/install/cuip_v2x_emergency_yield/share/cuip_v2x_emergency_yield/config/vehicle_shadow.yaml
#   c4ce3b583eaf440fb1ed63ad55a5d01b613cdd09194fe8443254af0a51f70206
```

### I.2 Read-only diagnostic-graph check (`autoware_launch` 6a96351)

Expect no output:

```bash
grep -rniE "emergency_yield|cuip_v2x|v2x_emergency" \
  /home/cav/autoware/src/launcher/autoware_launch/autoware_launch/config/system \
  /home/cav/autoware/install/autoware_launch/share/autoware_launch/config/system 2>/dev/null
```

### I.3 Read-only Python dependency check, before the build

```bash
source /opt/ros/humble/setup.bash
source /home/cav/autoware/install/setup.bash
python3 /home/cav/autoware/src/external/fake_srm_ws/tools/vehicle_test_panel/check_vehicle_shadow_dependencies.py \
  --stage prebuild \
  --panel-repo /home/cav/autoware/src/external/fake_srm_ws \
  --yield-repo /home/cav/autoware/src/external/cuip_v2x_emergency_yield \
  --output ~/vehicle_shadow_dependencies_prebuild.json
```

What the check does:
* It parses the Python sources of `fake_srm_generator`, `vehicle_test_tools` and
  `cuip_v2x_emergency_yield` without importing them.
* It locates every third-party top-level module with `importlib.util.find_spec`. On the
  development machine that was 26 modules, including PyQt5, numpy, pyproj, shapely, yaml,
  lanelet2, `autoware_lanelet2_extension_python` and the message packages.
* It looks up the required ROS packages, message definitions and executables.

What it never does: start ROS/DDS, install anything, or write anywhere except `--output`.

Exit codes: 0 means everything was found; 1 means something is missing, and the missing
items are listed. **Do not install anything on XM1 to fix a finding without review.**

### I.4 Read-only build-scope checks

Expect no output from the first command, and exactly three lines from the second:

```bash
cd /home/cav/autoware
colcon --log-base /dev/null list --names-only | sort | uniq -d                  # duplicate package names
colcon --log-base /dev/null list --names-only --packages-select fake_srm_interfaces fake_srm_generator vehicle_test_tools
```

### I.5 Build the three panel packages into the existing installation

```bash
cd /home/cav/autoware
colcon build --packages-select fake_srm_interfaces fake_srm_generator vehicle_test_tools
```

What the build changes:
* It builds only these three packages, adding `install/{fake_srm_interfaces,fake_srm_generator,vehicle_test_tools}`.
* colcon regenerates the top-level `install/setup.*` and `local_setup.*` scripts. That is
  normal for any targeted build.
* No other package, configuration, launch file, profile, ROS domain or DDS setting is
  changed.

Afterwards, run the dependency check again in a new shell with `--stage installed`. That
stage also checks the built packages and their executables.

```bash
source /opt/ros/humble/setup.bash
source /home/cav/autoware/install/setup.bash
python3 /home/cav/autoware/src/external/fake_srm_ws/tools/vehicle_test_panel/check_vehicle_shadow_dependencies.py \
  --stage installed \
  --panel-repo /home/cav/autoware/src/external/fake_srm_ws \
  --yield-repo /home/cav/autoware/src/external/cuip_v2x_emergency_yield \
  --output ~/vehicle_shadow_dependencies_installed.json
```

Keep this build scope for later builds as well. The repository also contains the
simulation-only packages `ev_test_tools` and `ev_test_panel_rviz`. A full, unrestricted
`colcon build` of `/home/cav/autoware` would now try to build them too. To avoid that, use
`--packages-skip ev_test_tools ev_test_panel_rviz`, or `--packages-select`.

## Startup checks (every session, before terminal 1)

| # | Check | Command / expectation | If it fails |
|---|---|---|---|
| S1 | Vehicle state | Parked, parking brake set, safety driver present. Autoware localized and a route set by the normal operator procedure, **not engaged**. | Do not start |
| S2 | Sources and hashes | Section I.1 commands give the listed values | Do not start; report |
| S3 | Dependencies | `--stage installed` check exits 0 | Do not start; report |
| S4 | No other coordinator or tap in domain 5 | In the operator shell: `ros2 node list \| grep -E "emergency_yield\|_vehicle_test_context_tap"` prints nothing | Stop that process first, or do not start |
| S5 | Test domains 191 and 192 unoccupied | `for d in 191 192; do echo "domain $d:"; env -u CYCLONEDDS_URI ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=$d ros2 node list --no-daemon; done` lists no nodes. The relay repeats this check automatically and refuses to start otherwise. | Find and stop the occupying run, for example an earlier session or a simulator panel; never reuse it |
| S6 | Operator shell is the vehicle's | `echo $ROS_DOMAIN_ID $ROS_LOCALHOST_ONLY $CYCLONEDDS_URI` shows XM1's settings (5, 0, its file) in terminal 1 | Use the operator's Autoware shell for terminal 1 only |
| S7 | Baseline | Optional: run the Stage B inspection tool. Record `/control/vehicle_cmd_gate/is_stopped` (stamp 0, `requested_sources` empty) and the domain-5 node list | — |

## Stationary SHADOW test procedure

Each terminal first runs the three environment lines from "XM1 paths".

| Terminal | Shell | Command |
|---|---|---|
| 1 relay | **operator's unmodified Autoware shell** (`ROS_DOMAIN_ID=5`, XM1's `CYCLONEDDS_URI`) | `$T/run_vehicle_shadow_relay.sh 5` |
| 2 coordinator | new shell | `$T/run_vehicle_shadow_coordinator.sh 5 pacifica_vehicle` |
| 3 backend | new shell | `$T/run_vehicle_shadow_backend.sh 5` |
| 4 GUI | new shell, display | `$T/run_vehicle_shadow_panel.sh` |
| 5 RViz (optional) | new shell, display | `$T/run_vehicle_shadow_rviz.sh` |

What to expect in each terminal:
* **Terminal 1** probes domains 192 and 191 (about 7 s). It then prints
  `[relay] vehicle domain 5 (tap pid …, subscribe-only) -> replica domain 192 (mirror pid …, localhost only)`.
* **Terminal 2** logs `SHADOW TEST COORDINATOR (passive) in replica domain 192` and
  `EXECUTION MODE SHADOW ... commandable interfaces: none`.
* **Terminal 3** reaches `isolation_verified`. The GUI status line shows no isolation error.

Read-only checks in a replica-domain shell:

```bash
export ROS_DOMAIN_ID=192 ROS_LOCALHOST_ONLY=1; unset CYCLONEDDS_URI
timeout 5 ros2 topic echo --once --no-daemon /v2x_vehicle_test/vehicle_shadow/relay_status   # "ok": true, forwarded counts rising
timeout 5 ros2 topic echo --once --no-daemon --full-length /v2x/emergency_yield/status | grep -oE \
  '"(execution_mode|deployment_profile|recommended_action|executed_action)": "?[a-z_]*"?|"violation_count": [0-9]+'
```

**Do not** echo `/v2x_vehicle_test/vehicle_shadow/observations/*` and do not publish anything
in the replica domain. An extra subscriber or publisher there is treated as an unexpected
endpoint, and delivery stops by design.

Running the scenario:

1. In the GUI, select the **behind** preset (station `0xF0000001` is fixed by the script) and
   start the virtual emergency vehicle.
2. Expected coordinator status:
   * a `BEHIND_APPROACHING` track;
   * `recommended_action: request_stop`;
   * `executed_action: none`;
   * `srm_hold.last_known_encounter: ["station", 4026531841]`;
   * `violation_count: 0`.
3. In the operator shell, `/control/vehicle_cmd_gate/is_stopped` stays as in the S7 baseline:
   the stamp stays zero, and `requested_sources` never contains `cuip_v2x_emergency_yield`.
4. Cancel or let the scenario finish. Then stop and restart **terminal 2** before the next
   scenario: shadow cannot finish an encounter.

### Teardown

Ctrl-C in terminals 5, 4, 3, 2, then 1. Afterwards:

```bash
ros2 node list | grep _vehicle_test_context_tap         # operator shell: nothing
for d in 191 192; do env -u CYCLONEDDS_URI ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=$d ros2 node list --no-daemon; done   # nothing
```

## Hypothetical evaluation of the real coordinator (vehicle stays in MANUAL)

**Why.** In the first XM1 session (05ccd09 / 278a7dc) the real coordinator classified all four
encounters correctly but stayed `IDLE: autonomous control not active`, because XM1 was kept in
MANUAL. Only the independent evaluator, which assumes autonomous readiness, produced
`request_stop`. The hypothetical evaluation lets the **real** coordinator show its own complete
recommendation logic while the vehicle stays parked and in MANUAL.

**What it is.** The coordinator runs a second, isolated instance of its own decision logic
(`cuip_v2x_emergency_yield/hypothetical_shadow.py`; see that repository's DEPLOYMENT.md) and
reports it under `status.hypothetical_evaluation`, separate from the real fields:

| Field | Meaning |
|---|---|
| `actual_operation_mode`, `actual_autonomous_ready` | The vehicle's observed mode, unchanged (MANUAL: `STOP`/`false`) |
| `hypothetical_decision_eligible`, `eligibility_reason` | Fresh localization, valid route (state SET), current operation-mode context (single mirror publisher of this session, not in transition) and a fresh emergency-vehicle observation; otherwise every blocker is listed |
| `assumed` | Four labelled substitutions, each value starting `ASSUMED:`: `autonomous_control`, `stop_acceptance`, `standstill` (the parked vehicle's measured standstill counted as standstill under the assumed stop), `resume_readiness` |
| `state`, `reason`, `recommended_action` | The hypothetical decision (IDLE → MONITORING → STOPPING `request_stop` → WAITING_FOR_AMBULANCE → RESUMING `release_stop` → IDLE) |
| `assumed_stop_held`, `normal_driving_resumed_hypothetically` | Hypothetical gate state, never a measured one |
| `release_verified`, `release_meaning` | Always `false`; a hypothetical `release_stop` is the decision logic only and **never verified physical release safety** |
| `executed_action` | Always `none` |
| `available`, `unavailable_reason` | False when isolation is lost; the evaluation then resets and recommends nothing |

The real `state`, `reason`, `recommended_action` and `executed_action` keep their exact meaning
and values (`IDLE`, `autonomous control not active`, `none`, `none` in MANUAL). The operation
mode topic is never modified or republished.

**Read-only towards the real coordinator.** The evaluation reaches the node only through a
wrapper that refuses every assignment, estimates the classifier on a private copy of the
tracker and calls only side-effect-free methods. The yield tests compare a deep snapshot of the
real policy, SRM hold, re-trigger suppression, tracker, encounter ownership, action authority,
sessions and timers before and after repeated hypothetical steps (MANUAL and AUTONOMOUS), and
every publication of the node with the evaluation off and on, including a real `request_stop`
in AUTONOMOUS: identical apart from the added block and wall-clock ages.

**Where it can run.** Only in the replica domain 192 with the dedicated test input:
* The node refuses to start with the switch unless the profile is `shadow` with
  `execute_actions: false`, dedicated SRM/BSM test topics (not `/v2x/srm`, `/v2x/bsm`),
  `ROS_LOCALHOST_ONLY=1`, no `CYCLONEDDS_URI`, and `ROS_DOMAIN_ID` equal to
  `shadow_evaluation.replica_domain` (a reserved test domain 128–232; 192 on XM1). Domain 5,
  every active profile and the production shadow profile are refused.
* The launches and scripts accept `--hypothetical` only with replica domain 192.
* While running, it is unavailable unless every vehicle-context input comes only from
  `vehicle_test_context_mirror`, no vehicle-control service exists in the domain, there is a
  single coordinator status publisher and the authority grants nothing.
* The switch is in a separate test input, `vehicle_shadow_hypothetical_test_input.yaml`. It is
  the ordinary test input plus `shadow_evaluation: {hypothetical_autonomy: true,
  context_source_node: vehicle_test_context_mirror, replica_domain: 192}` and nothing else
  (`verify_test_input`). No production profile contains it.
* The backend checks the coordinator status against the test input. If the input enables the
  evaluation but the coordinator does not report it (for example 05ccd09 installed), delivery is
  refused. The reverse mismatch is refused too.

**How to run.** Same procedure and terminals; add `--hypothetical` to terminals 2 and 3 (both
must match):

| Terminal | Command |
|---|---|
| 2 coordinator | `$T/run_vehicle_shadow_coordinator.sh 5 pacifica_vehicle --hypothetical` |
| 3 backend | `$T/run_vehicle_shadow_backend.sh 5 ~/vehicle_shadow_runs --hypothetical` |

Terminal 2 logs `hypothetical evaluation ENABLED (reported separately, never executed)`.
Read-only check in a replica-domain shell:

```bash
timeout 5 ros2 topic echo --once --no-daemon --full-length /v2x/emergency_yield/status | grep -oE \
  '"(state|recommended_action|executed_action|actual_operation_mode|eligibility_reason)": "[^"]*"|"(available|actual_autonomous_ready|hypothetical_decision_eligible)": [a-z]+'
```

Expected for a **behind** scenario with XM1 parked in MANUAL:
* Real fields: `state: IDLE`, `reason: autonomous control not active`, `recommended_action: none`,
  `executed_action: none`, throughout.
* Hypothetical block: `available: true`, `actual_operation_mode: STOP` (or whatever XM1 reports),
  `actual_autonomous_ready: false`; while the ambulance is behind: `BEHIND_APPROACHING`,
  `MONITORING` then `STOPPING` with `recommended_action: request_stop` once, then
  `WAITING_FOR_AMBULANCE`; after the passage (`AHEAD_MOVING`, beyond 150 m): `RESUMING`
  `release_stop`, then `IDLE`. `executed_action: none` throughout.
* Operator shell: `/control/vehicle_cmd_gate/is_stopped` unchanged from the S7 baseline.

The hypothetical evaluation completes an encounter, so it does not need a coordinator restart
between scenarios. The real coordinator in MANUAL never leaves `IDLE` either. Restart terminal 2
anyway if a scenario was aborted.

**Records.** Each scenario directory in `~/vehicle_shadow_runs/<UTC>_<id>/` holds:

| File | Source |
|---|---|
| `samples.jsonl` | Generator samples (existing), with the evaluator result embedded |
| `real_coordinator_status.jsonl` | Every status message of the **real** coordinator, complete (all actual fields and the whole `hypothetical_evaluation` block), from the scenario start until 10 s after its end. Each line: `utc`, `mono_s`, `scenario_elapsed_s`, `after_scenario_end`, `scenario_id` (directory name), `session`, `scenario`, `station_id`, `source: real_coordinator`, `status` |
| `independent_evaluator.jsonl` | Every **independent evaluator** result for the same scenario, same timestamps and identifiers (`source: independent_evaluator`) |
| `comparison.json` | State/recommendation sequences of the real coordinator, its hypothetical block and the evaluator; class sequences; first `request_stop` of each; first hypothetical `release_stop`; `agreement`; a note that the release is not verified |

The two `.jsonl` files are always separate; the evaluator assumes no accepted stop, so compare
the `request_stop` onset and the classification, not the later states. The ordinary
configuration writes the same files without the hypothetical block.

**Deployment steps on XM1** (read-only checks first; nothing else changes):
1. Emergency Yield: check out the reviewed commit of `feature/shadow-hypothetical-evaluation`
   (DEPLOYMENT_LOCK.md) in `/home/cav/autoware/src/external/cuip_v2x_emergency_yield`, verify it
   with the updated `vehicle-shadow-yield-source.sha256`, and confirm the installed
   `vehicle_shadow.yaml` still hashes to `c4ce3b58…0206` (the production profile is unchanged).
2. Panel: check out the reviewed panel commit (I.1).
3. Rebuild with the I.5 command, adding `cuip_v2x_emergency_yield` to `--packages-select`. This
   rebuilds only these packages; no Autoware configuration changes. If XM1 provides Shapely
   through its existing isolated `PYTHONPATH` entry, export it in every terminal before the
   environment lines; the relay, tap, mirror, coordinator and backend keep `PYTHONPATH` (only
   `CYCLONEDDS_URI` is removed).
4. Run the S1–S7 checks, then the procedure with `--hypothetical` on terminals 2 and 3.
5. The ordinary procedure (without `--hypothetical`) is unchanged and remains available.

## Failure conditions and automatic reactions

| Condition | Detected by | Automatic reaction | Operator action |
|---|---|---|---|
| Test domain 191 or 192 occupied at start | relay startup probe | relay refuses; nothing started | S5 |
| Shell domain ≠ `--vehicle-domain`, or domains not distinct/reserved | relay, launches, backend | refuse to start | fix the command |
| Coordinator started with a custom `CYCLONEDDS_URI`, non-localhost or wrong domain | coordinator launch | refuses; nothing started | use the script |
| Installed `vehicle_shadow.yaml` or the test input differs from the reviewed version | `verify_test_input` (both launches, backend) | refuse to start | report; do not edit files |
| Tap sees own endpoints, a second tap, or a broken pipe | tap | tap exits 3 → supervisor stops the mirror and exits 1 (`FAIL CLOSED`) | abort |
| Mirror sees a corrupt frame, pipe EOF or stale tap status | mirror | `relay_status.ok=false`, then exits 4 → supervisor exits 1 | abort |
| Vehicle gate `is_stopped` publisher missing, duplicated, replaced, restarted, wrong QoS or type | tap (S2) | replica `is_stopped` withdrawn (`gate_trusted: false`, reason in `gate_trust`); delivery refuses; a new trusted gate gets a new replica publisher and its current latched state | abort |
| Tap stalled > 1 s | tap (S2) | gate session closed; a new session re-reads the gate's latched state through a new reader | none (recorded in `gate_trust.tap.stalls`) |
| Mirror stalled > 1 s | mirror (S2) | replica `is_stopped` withdrawn and kept withdrawn (a closed session never reopens) | abort; restart the replica stack and the relay |
| Relay status stale (> 1 s), not ok, or wrong domains | delivery | every message dropped, goals refused | abort |
| Unexpected node, subscriber, publisher, client, control service/topic, or `/v2x/srm`/`/v2x/bsm` in the replica | `replica_graph_error` | messages dropped, goals refused while present | abort unless you caused it |
| Coordinator not passive SHADOW, `violation_count` > 0, or status/heartbeat > 1 s old | delivery | messages dropped, goals refused | abort; report |
| Shadow yield node dies | supervisor watchdog | ERROR `/diagnostics` **in replica domain 192 only**; delivery refuses (heartbeat) | abort |
| Wrong station, stale/future/replayed message, or cancelled session | inherited `receive` | message dropped | none |
| Hypothetical switch outside shadow profile, outside a localhost reserved domain, or with a `CYCLONEDDS_URI` | yield node start | refuses to start | use the scripts |
| `--hypothetical` on one of terminals 2/3 only, or an installed yield package without the feature | delivery (`coordinator_status_error`) | messages dropped, goals refused | match the flags; install the reviewed commit |
| A second publisher of any vehicle-context topic, or a vehicle-control service, in the replica | coordinator (hypothetical gate) and delivery | hypothetical `available: false`, reset, nothing recommended; delivery refused | abort unless you caused it |
| Stale/missing localization, route not SET, or no fresh SRM/BSM | hypothetical eligibility | `hypothetical_decision_eligible: false`, no new recommendation (an active hypothetical yield holds, as the real policy does) | none |

## Abort procedure

Abort if any of these happens:
* terminal 1 prints `FAIL CLOSED`;
* the GUI shows an isolation error you did not cause;
* any `requested_sources` entry or vehicle behavior change appears;
* the coordinator reports anything other than shadow, or `violation_count > 0`;
* the vehicle computer becomes overloaded.

1. Ctrl-C terminal 4 (GUI) and terminal 3 (backend). This stops all synthetic observations at
   their source.
2. Ctrl-C terminal 2 (coordinator), then terminal 1 (relay). The tap leaves domain 5.
3. If any of them does not exit within 10 s, use `kill -INT <pid>`, then `kill -TERM <pid>`.
   Use only the PIDs these terminals printed. Never stop Autoware processes.
4. Run the teardown checks. Collect `~/vehicle_shadow_runs`, `~/.ros/log` and the terminal
   output, and report them.
5. Vehicle control stays with the safety driver and Autoware's own procedures throughout.
   This tool has no command path to release or recover anything.

## Resource usage

Measured on the development machine during a scenario (behind approach, 10 Hz SRM+BSM; tiny
test map; 4-point trajectory at 25 Hz). CPU is the percentage of one core.

| Process | Domain | CPU | RSS |
|---|---|---|---|
| tap | vehicle | 2.5 % | 56 MiB |
| mirror | replica | 2.2 % | 57 MiB |
| emergency_yield (shadow) | replica | 8.2 % | 100 MiB |
| yield_supervisor | replica | 2.5 % | 51 MiB |
| backend (generator, live reader, sink) | replica + shadow | 25.5 % | 103 MiB |
| evaluator | shadow | 6.6 % | 93 MiB |
| emergency_yield, hypothetical evaluation on (MANUAL, 3 runs) | replica | 8.6–8.7 % (8.1–8.3 % off) | 100 MiB |
| GUI, RViz (not measured) | shadow | — | — |

Relay pipe throughput was about 26 kB/s.

Expected differences on XM1:
* **Throughput.** The pipe throughput scales with Autoware's real odometry and trajectory.
  For example, about 50 Hz odometry (~0.7 kB) plus a 10 Hz trajectory of a few hundred
  points (~100 B each) is roughly 0.1–0.3 MB/s. That is local pipe traffic only.
* **Map memory.** The tap and the mirror each keep one serialized copy of the latest
  `/map/vector_map`. The mirror also deserializes it once for a type check. Expect a few times
  XM1's binary map size in transient memory per process.
* **Load on domain 5.** The tap adds one DDS participant and 8 readers. Each Autoware
  publisher of those topics sends to one more reader. Latched topics, notably the map,
  deliver their sample once at tap start. Watch CPU and network on XM1 during the first
  session.

## First XM1 stationary SHADOW session (05ccd09 / 278a7dc, on the vehicle)

Reported by the operator; ordinary configuration, without the hypothetical evaluation. XM1
parked in MANUAL.

* Revisions: Emergency Yield 05ccd09, panel 278a7dc.
* Context: map 103 lanelets; route 48 lanelets, 1984 m.
* Four scenarios, all with successful classification and passage detection: classes
  `ACQUIRING → BEHIND_APPROACHING → AHEAD_MOVING`.
* 1483 SRM and 1483 BSM messages accepted, 0 rejected.
* Delivery latency P50 7 ms, P95 10 ms, P99 12 ms.
* 0 reported authority violations.
* The real coordinator stayed `IDLE: autonomous control not active` (MANUAL), as designed; only
  the independent evaluator produced `request_stop`. This motivated the hypothetical evaluation
  below, which has **not** been run on XM1.

## Development-machine validation (2026-12-11)

The results in this section come from the development machine with stand-in vehicle domains,
not from XM1.

Environment:
* Overlays: `/opt/ros/humble`, `cuip_aai_ws`, `ev_pullover_ws` (cuip_v2x_emergency_yield
  05ccd09), and this branch's build.
* `rmw_cyclonedds_cpp`.
* Test domains only: 150–155, plus the existing suite's domains. Domain 5 was never used.

**`test/test_vehicle_shadow.py`: 52 unit tests.**
* Contract:
  * domains and reserved station;
  * pinned test input and production hash;
  * coordinator status gates;
  * relay status;
  * 18 replica-graph intrusions;
  * relay frame corruption;
  * tap, mirror, supervisor and probe environment refusals;
  * the real tap node owns no endpoint;
  * backend argument refusals;
  * per-message stale, future, wrong-station, malformed, isolation-lost and cancel cases;
  * heartbeat and source gates;
  * sink restrictions.
* New in this revision:
  * **One-way by construction.** The tap code has no stdin, read or publisher use. The
    supervisor gives the tap `stdin=/dev/null` and the mirror `stdout=/dev/null`. The mirror
    refuses subscriptions.
  * **No inherited DDS file.** Every test-domain child environment drops `CYCLONEDDS_URI` and
    sets `ROS_LOCALHOST_ONLY=1`. The probe refuses a custom file.
  * **Scripts.** The coordinator, backend and panel scripts were started from a simulated
    vehicle shell (domain 5, `ROS_LOCALHOST_ONLY=0`, custom `CYCLONEDDS_URI`) with a recording
    stub `ros2`. Each ran with domain 192 or 191, `ROS_LOCALHOST_ONLY=1` and no
    `CYCLONEDDS_URI`.
  * Active vehicle delivery and the `active-closed-course` mode stay refused.

**`test/test_vehicle_shadow_integration.py`: one end-to-end test** (about 35 s).
* Setup:
  * A stand-in vehicle domain uses `ROS_LOCALHOST_ONLY=0` and a custom `CYCLONEDDS_URI`
    bound to 127.0.0.1.
  * It publishes a latched context, including `is_stopped` with a zero stamp.
  * It counts `set_stop` and 7 trap services.
  * The real relay, the coordinator launch with the installed, unchanged 05ccd09 nodes, and
    the backend/evaluator launch run as separate processes.
* Results:
  * **Occupied test domain.** With a leftover node in the shadow domain, the relay refused
    (`shadow test domain … is occupied by: leftover_vehicle_test_panel. … nothing was started`)
    and no tap was created.
  * **Kernel view of the relay.** Tap fd 0 = `/dev/null`; tap fd 1 and mirror fd 0 are the
    same pipe; mirror fd 1 = `/dev/null`. The tap's environment has the vehicle's
    `CYCLONEDDS_URI` and `ROS_LOCALHOST_ONLY=0`. The mirror has no `CYCLONEDDS_URI` and
    `ROS_LOCALHOST_ONLY=1`.
  * **Coordinator refuses the vehicle DDS file.** Launched with the vehicle's
    `CYCLONEDDS_URI`, the coordinator launch refused and no process started.
  * **Clean replica and shadow processes.** The yield node and supervisor ran with no
    `CYCLONEDDS_URI`, localhost only, in the replica domain. The backend and evaluator were
    started from a simulated vehicle shell and ran with an empty `CYCLONEDDS_URI`, localhost
    only. Their `main()` also removes the variable before any context exists.
  * **Scenario.**
    * SRM and BSM were delivered and all were accepted.
    * The coordinator classified `BEHIND_APPROACHING`, recommended `request_stop` and executed
      `none`, with last encounter `["station", 4026531841]`.
    * Cancellation drained, and a wrong-station goal was rejected.
    * Five live intrusions each blocked delivery: an extra subscriber, a `set_stop` server, a
      `control_cmd` publisher, a `/v2x/srm` subscriber and a competing publisher.
  * **No back-flow.**
    * Marker messages published in the replica domain were not received in the vehicle
      domain. They were `is_stopped` with `requested_sources=['REPLICA_BACKFLOW']`, odometry
      at x = -12345, `/v2x/srm`, `/v2x/bsm` and `/diagnostics`.
    * Delivery was blocked while they were present.
    * The vehicle domain received 0 messages on every watched topic, 0 `set_stop` calls and 0
      trap calls. Its only foreign node was one hidden tap holding only subscriptions.
  * **Watchdog ERROR in the replica only.** Killing the yield node gave the watchdog ERROR
    in the replica and 0 `/diagnostics` messages in the vehicle domain.
  * **Relay loss.** Killing the tap made the relay exit 1, and delivery refused.
* The integration test passed 5 of 5 runs.
* Full panel suite: **232 passed**. That is the 179 existing tests plus 52 unit tests plus
  1 integration test. Two existing tests were adapted to the retired
  `vehicle_ev_classifier.yaml`: they fall back to `vehicle_in_lane_stop.yaml`.
* Dependency check: passed in both the `prebuild` and `installed` stages. In an environment
  without ROS it exited 1 and listed the missing modules.
* Documented read-only commands were exercised on test domain 155: `colcon list`
  duplicate/scope checks and `ros2 node list --no-daemon` occupancy.
* Evidence: `/home/gazi/v2x_emergency_ws/validation/vehicle_shadow_integration_20261211/`
  (development machine).

**Hypothetical evaluation (2026-12-11, development machine only).** Overlays as above, with
cuip_v2x_emergency_yield `feature/shadow-hypothetical-evaluation` (commit in DEPLOYMENT_LOCK.md).
* `cuip_v2x_emergency_yield/test/test_hypothetical_shadow.py`: 58 unit tests on the real node
  (mocked ROS boundary):
  * start refusals: profiles, execute, domain 5/0/unset/233, replica-domain mismatch, -1, 5 and
    non-integer pins, operational SRM/BSM topics, localhost, `CYCLONEDDS_URI`, source node;
  * read-only: deep snapshot of the real coordinator state (policy, SRM hold, suppression,
    tracker, encounter ownership, authority, sessions, timers) unchanged across repeated
    hypothetical steps in MANUAL and AUTONOMOUS; the node wrapper refuses assignment; every
    publication identical with the evaluation off and on (MANUAL, and AUTONOMOUS with a real
    `request_stop`), apart from the block and wall-clock ages;
  * full lifecycle before, during and after the passage; labels (`ASSUMED:`, `release_verified`
    false, `release_meaning`);
  * ineligible: stale and missing localization; route UNSET/ARRIVED/CHANGING; missing, stale
    (publisher replaced, no new message) and transitioning operation mode; route change during a
    yield; wrong station; SRM stale before trigger; SRM loss during a yield holds;
  * unavailable: five isolation losses (foreign or second context publisher, control service,
    second coordinator, authority violation); evaluation error isolated from the real tick;
  * no ROS endpoint in the module (AST); classifier focus mismatch not evaluated; production
    `vehicle_shadow.yaml` hash unchanged.
* `test/test_vehicle_shadow.py`: 72 unit tests (20 new: hypothetical test-input verification and
  mismatches including the replica pin, status expectation both ways, `executed_action` must be
  `none`, launch switch and replica-192 requirement, script flags and refusals, separate
  per-scenario records with identifiers and the complete status).
* `test/test_vehicle_shadow_hypothetical.py`: one end-to-end test (about 60 s), stand-in vehicle
  domain 155 in MANUAL with a custom `CYCLONEDDS_URI`, replica 192, shadow 191:
  * ordinary configuration: real coordinator `IDLE`, `autonomous control not active`, no
    hypothetical block, nothing recommended;
  * hypothetical backend against an ordinary coordinator: delivery refused;
  * hypothetical configuration, behind 100 m at 15 m/s: classes `ACQUIRING → BEHIND_APPROACHING
    → AHEAD_MOVING`; real coordinator `IDLE`/`none` throughout; hypothetical `request_stop` at
    1.17–1.32 s, passage at 6.71–6.74 s, `release_stop` (labelled unverified) at 18.70–18.77 s,
    back to `IDLE`; independent evaluator `request_stop` at 1.30–1.40 s (onset difference
    ≤ 0.13 s); class sequences equal; records carry identifiers and the complete status;
  * route state UNSET relayed from the vehicle domain: not eligible, nothing recommended;
  * a second `/api/operation_mode/state` publisher in the replica: hypothetical unavailable,
    delivery refused;
  * vehicle domain: 0 `set_stop`/trap calls, 0 synthetic or diagnostic messages, operation mode
    published by the fixture only;
  * coordinator CPU 8.1–8.6 % without, 8.7–9.1 % with the evaluation; RSS about 100 MiB.
  Passed 3 of 3 runs. Evidence: `/home/gazi/v2x_emergency_ws/validation/hypothetical_shadow_20261211/`.

## Remaining blockers before the XM1 shadow session

1. The tap has not been tried with XM1's real `CYCLONEDDS_URI`, interfaces and participant
   limits. Only a loopback emulation was tested. If participant slots are exhausted, the tap
   cannot join, and the relay fails closed.
2. The section I.2 diagnostic-graph check on XM1 (`autoware_launch` 6a96351) is still to be
   done.
3. The section I.3 dependency check on XM1 is still to be done.
4. The real resource load on XM1 (map size, trajectory rate) is unmeasured. Watch it in the
   first session.
5. Building inside `/home/cav/autoware` adds the repository's simulation-only packages to a
   future unrestricted build's scope (section I.5).
6. The Emergency Yield checkout on XM1 must move from 05ccd09 to 638e278 and be rebuilt
   (deployment steps above). The hypothetical evaluation has not been run on XM1.
7. The isolated Shapely `PYTHONPATH` entry used on XM1 is not recorded in these repositories;
   the operator must supply it (deployment step 3).

## Safety limitations

* **Not zero-impact on domain 5.** The tap adds one participant and 8 readers, and latched
  samples are delivered once more. It publishes nothing, but it is not physically passive.
* **Isolation is a software property of this host.** It covers the DDS graph, process
  environments and OS pipe. Network hardware, radio or OBU inventory, and other hosts on
  XM1's network are not verified.
* **Shadow only.** Recommendations come from relayed context, with millisecond pipe
  latency. They do not measure on-vehicle actuation timing.
* **Shadow latch.** Shadow cannot complete an encounter lifecycle, so restart the coordinator
  between scenarios.
* **Hypothetical evaluation is not readiness evidence.** It assumes autonomous control, stop
  acceptance, standstill under that stop and resume readiness (all labelled `ASSUMED:`); it
  shows the decision logic only. A hypothetical `release_stop` is not verified physical release
  safety (`release_verified: false`). It evaluates one
  emergency vehicle at a time and does not model re-trigger suppression or operator release.
* **Wrong-way passage.** If an emergency vehicle passes the wrong way and SRM is lost
  immediately afterwards, operator recovery is needed in active modes (DEPLOYMENT.md, "Known
  behavioral limitations"). This is not exercised in shadow.
* **Startup parameter event.** The backend's existing live reader emits one
  `/parameter_events` message at start, in the replica domain only.
* **The stage B `vehicle.launch.py` procedure is separate.** It runs a coordinator directly in
  domain 5 and is not covered by this isolation. The `/diagnostics` caveat applies to it.
* **Active physical-vehicle delivery stays disabled.** `ActiveVehicleDelivery` always raises,
  `active-closed-course` is refused, and no code path publishes into the vehicle domain.
