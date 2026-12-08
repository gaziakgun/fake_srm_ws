# Minimal observation delivery integration design

Status: proposed, not implemented or authorized for deployment. Date: 2026-12-08.
Accepted observation-only implementation:
`29b9c8388ec73ef8a449ea18eaf850f0a3071db6`, `feature/vehicle-test-panel`.
Its 156 passing tests cover isolated generation and message processing, not delivery
to an independently running action-owning yield node or vehicle maneuver completion.

## Existing components and responsibilities

Reuse the current GUI, scenario engine, path utilities, message builders,
visualization, cancellation and logs without another frontend or generator.
Do not develop another classifier, evaluator or yield algorithm. The existing
isolated evaluator remains unchanged as a shadow diagnostic; its hypothetical
intents are never used to drive the independently running yield node.

The operator independently starts Autoware and the existing yield node, localizes,
sets a destination and engages driving. The panel then spawns/moves an ambulance
and publishes synthetic observations. Only the existing yield node interprets
those observations and owns its normal requests to Autoware. The panel never
resets localization, changes routes, sends a destination, changes engagement,
sets/clears ego velocity limits, sends stop/steering commands, confirms resume,
releases safety holds or kills/restarts algorithm nodes.

## Smallest proposed delivery connection

Keep the generator and its read-only live reader in the current architecture.
Add only a narrowly scoped, separately launched **one-way observation forwarder**.
It copies serialized `std_msgs/msg/String` payloads to the independently running
yield node's configured inputs. It has no classification, motion, decision or
control logic and is not a general ROS domain bridge.

```mermaid
flowchart LR
  G[Existing observation generator] -->|SRM and BSM only| F[Proposed fixed observation forwarder]
  F -->|Dedicated input topics| Y[Independently running existing yield node]
  Y --> A[Existing Autoware planning and control]
  L[Existing read-only live reader] --> G
  G --> V[Existing RViz and logging]
```

Use two different DDS domains: generator/test domain and isolated simulator domain
(or, only after authorization, the research vehicle domain). Do not move the yield
node into the shadow domain, join the domains generally, or forward its control
outputs back through the panel. The existing live reader reads the simulator or
vehicle context; it retains no publishers or service clients on that domain.

| Contract | Proposed mapping |
|---|---|
| Source SRM | `/v2x_vehicle_test/simulation/observations/srm` in the generator domain |
| Source BSM | `/v2x_vehicle_test/simulation/observations/bsm` in the generator domain |
| Target SRM | Dedicated `/v2x_vehicle_test/integration/observations/srm` in the simulator domain |
| Target BSM | Dedicated `/v2x_vehicle_test/integration/observations/bsm` in the simulator domain |
| Existing yield-node configuration | Set its existing `srm_topic` / `bsm_topic` parameters to the two target topics in an independently supplied test YAML |
| Message/QoS | Preserve JSON bytes and source timestamps; best effort, volatile; output depth 1, matching the existing generator; production classifier input depth 20 |

Topic names above are the proposed simulator contract, not currently available
delivery endpoints. Vehicle endpoint/domain choices require the separate deployment
review. Never default the forwarder to shared radio reception topics `/v2x/srm` or
`/v2x/bsm`. No payload re-encoding, station-ID translation or timestamp refresh is
needed; the existing parsers must receive the original generated messages.

The forwarder reads only the two source topics and existing generator session/status
needed to stop forwarding when that session ends or becomes stale. It publishes
only the two fixed target observation topics. It has no service/action clients,
node-lifecycle commands, route/pose/engagement interfaces or arbitrary remaps.
It must not forward `/clock`, TF, live context, markers, algorithm outputs or safety
commands. Use volatile delivery and bounded queues; flush pending work on cancel,
session loss or disarm. Already transmitted packets can arrive during cancellation;
measure and bound that drain time. Reconnect must not replay an old session.

Current `policy.graph_error` deliberately rejects an extra forwarder node, and
current profiles cannot configure vehicle publishers. Therefore adding this process
alone will fail isolation checks today. A future dedicated simulator delivery
profile must explicitly admit only the forwarder's fixed source-side endpoints and
verify its target-domain permissions. Backend/evaluator deployment-profile matching
must remain consistent. Keep the existing `shadow` and `simulation-validation`
contracts and their rejection of unapproved bridges unchanged. No impersonation of
an already approved node name or general relaxation of the allowlist is acceptable.
This profile work changes transport permission only, not evaluator/classifier logic.

## Station IDs and source configuration

The current GUI randomly chooses a reserved station ID in
`0xF0000000..0xFFFFFFFF`. The inspected classifier YAML accepts `[19]`, so it would
reject these observations. Its `monitored_station_ids` filters both SRM and BSM;
matching SRM stationID and BSM TemporaryID identify one virtual ambulance.

The minimal reproducible solution is a future startup-only fixed reserved ID option
on the existing client, retaining the random default for current shadow operation.
Configure that same ID in the independently launched yield node's dedicated test
YAML. This needs no new GUI controls or algorithm changes. Do not rewrite IDs in
the forwarder, use station 19 to bypass the filter, or change the production YAML.
The existing `allow_test_stations` option affects only the isolated evaluator.

The yield node must already be running with the intended input topics, classifier
and input feature gates, station filter and reviewed action settings. If its startup
configuration differs, the operator handles that separately; the panel never
reconfigures or restarts it. Verify the actual effective parameters and installed
revision rather than assuming a source YAML describes the running node.

## Isolated planning-simulator stage

1. Independently start a planning simulator and exactly one existing yield node on
   a verified simulator-only domain. Exclude vehicle/DBW/radio interfaces, external
   bridges and competing observation publishers. Retain the existing algorithm's
   normal supervisor/ownership mechanisms. The automated simulation panel remains
   available separately; do not let its scenario automation drive the same trial.
2. Use a separate test YAML for the yield node with the dedicated input topics and
   reserved ID. No algorithm or Autoware source changes are needed. Simulated action
   settings belong to that independently managed deployment, not to the panel.
3. Initially use the planning simulator with wall-clock-compatible message stamps
   and clocks. The accepted generator requires fresh wall-clock map-frame odometry
   and stamps SRM/BSM with UTC; arbitrary paused/accelerated `/clock` operation is not
   supported by simply relaying messages. Do not forward or spoof `/clock`.
4. Operator localizes, selects the destination and engages the simulator independently.
   Start the existing generator/GUI and, only with the future reviewed simulator
   delivery profile, the observation forwarder. The existing isolated evaluator may
   continue diagnostics but does not replace the independently running yield node.
5. Begin with one moving ambulance behind ego and the existing in-lane stop behavior.
   Keep pull-over, Move Over, oncoming, crossing, lane changes and lateral right bias
   disabled in the dedicated initial test configuration. Do not assume disabling
   an oncoming parent gate alone disables the separate right-bias default.

Before considering vehicle delivery, verify SRM-only, BSM-only and combined reception
in the **actual existing yield node's ROS callbacks**: matching identities, parser
acceptance, measured rate/latency, classification, decision, algorithm-owned stop
request and simulated ego motion. Repeat relevant stale/delay/drop/duplicate/malformed
and source-switching cases. Confirm wrong IDs are rejected, unrelated publishers
are excluded, and neither panel nor forwarder has any control endpoints. Verify
Cancel/loss/disconnect stops future forwarding, clears only synthetic visualization
and never calls resume/reset/release. Retain generated/received counters, config
hashes, observation bags, algorithm/supervisor status and simulated motion evidence.
These integration tests remain pending; the accepted 156 tests do not establish them.

## Later research-vehicle stage — disabled pending separate review

Reuse the same observation contract only after explicit authorization, dedicated
integration/safety approval, verified external V2X receive **and transmit** isolation,
an independently demonstrated emergency stop/manual takeover, closed-course preflight
and required SIL/HIL evidence. DDS domain IDs, node names and station filters alone
are not authenticated isolation. Inventory actual radio/decoder/bridge paths and
verify endpoint/network permissions and exclusion of synthetic-message radio egress.

Keep the existing active adapter's unconditional refusal. A GUI selection, YAML
boolean or simulator profile must never authorize vehicle delivery. Future enablement
requires a separate reviewed implementation/deployment change, not a remap workaround.
Do not edit production profiles, reuse simulator clock assumptions on hardware,
or instantiate a second actuation-owning yield coordinator.

The initial vehicle scope is one approved in-lane stopping case with measured speed,
latency, stopping-distance and abort limits, followed by inspection. Pull-over,
Move Over, oncoming/crossing and recovery/resume need later distinct approval.
Complete full-node simulator integration, isolation/failure tests and HIL with
independent physical motion inhibition before requesting physical-test authorization.
Actual vehicle software/configuration, station binding, independent emergency-stop
performance and course-specific limits are still unverified blockers.

Cancel or disarm stops observations only. The yield node retains its normal timeout,
stop ownership and release behavior; source loss is not an emergency stop or proof
that a vehicle remains held. The driver/safety operator must use the independently
approved stop/takeover procedure on abort. No automatic resume confirmation, hold
release, algorithm shutdown or recovery is added to the panel or forwarder.

## Implementation boundary and current status

Future work is limited to the fixed two-topic forwarder, its separate simulator
delivery profile/permission checks, startup station-ID binding on the existing
client and independent deployment configuration/integration tests. Nothing in this
document implements or starts them. No new GUI, generator, classifier, evaluator,
yield algorithm, Autoware planning or control logic is required or introduced.

Source inspection: panel `policy.py`, `delivery.py`, `backend.py` and launch profile
at the accepted commit; algorithm `emergency_yield_node.py`, `ev_node.py` and launch
configuration at dependency pin `69acab6067e5b7c331a4cabd985879f89a74dd9c`.
See [the dependency lock](DEPLOYMENT_LOCK.md) and
[observation-only validation](../VEHICLE_TEST_RESULTS.md). Publication and deployment
remain separate decisions; no push or deployment accompanies this design.
