# Shadow test dependency and publication lock

This document describes a later reproducible shadow setup, not deployment approval.
The active closed-course vehicle adapter is disabled. No production configuration,
map, vehicle profile, freeze tag or remote branch is changed by this work.

## Physical-vehicle SHADOW integration (XM1): required Emergency Yield commit

The XM1 SHADOW test path ([VEHICLE_SHADOW_INTEGRATION.md](VEHICLE_SHADOW_INTEGRATION.md)),
with or without the hypothetical evaluation, requires exactly this reviewed Emergency Yield
commit. It supersedes 05ccd09 (the commit of the first XM1 session, pinned by panel commit
278a7dc) and, for this path, the 69acab6 algorithm pin below; 69acab6 remains the pin of the
earlier observation-only evidence.

| Item | Value |
|---|---|
| Repository | `https://github.com/gaziakgun/cuip_v2x_emergency_yield.git` |
| Branch | `feature/shadow-hypothetical-evaluation` (draft PR into `feature/vehicle-deployment-hardening`, not merged) |
| Required commit | `638e2787fa2a279c6661618f8189bae4f30c600a` |
| Parent | `05ccd09cbf44721d5621682768fff1127870af7d` (`feature/vehicle-deployment-hardening`, draft PR #4) |
| Change against 05ccd09 | new `hypothetical_shadow.py`; `emergency_yield_node.py` (parameter defaults, start refusal, one status block, all only with the switch); `test/test_hypothetical_shadow.py`; `CMakeLists.txt` test registration; `DEPLOYMENT.md`. Without the switch the coordinator's behaviour and status are unchanged. |
| XM1 checkout | `/home/cav/autoware/src/external/cuip_v2x_emergency_yield`, built into `/home/cav/autoware/install` |
| Production `config/vehicle_shadow.yaml` sha256 | unchanged: `c4ce3b583eaf440fb1ed63ad55a5d01b613cdd09194fe8443254af0a51f70206` (enforced at runtime by `vehicle_shadow.PRODUCTION_SHADOW_SHA256`) |
| Test input `vehicle_shadow_test_input.yaml` sha256 | `5495497b0080039ab5e4bbf68a353eaa29769886d6e4f1bc3f68256f69873c88` |
| Test input `vehicle_shadow_hypothetical_test_input.yaml` sha256 | `c51836f1e873d8a4fa0bcc2db0d3369c7d6d86216f88b834053ee42213556548` (ordinary test input + `shadow_evaluation` block only; `verify_test_input`) |
| Runtime sources at that commit | `vehicle-shadow-yield-source.sha256` (49 files: `CMakeLists.txt`, `package.xml`, `config/*.yaml`, `cuip_v2x_emergency_yield/*.py`, `launch/*.py`; paths relative to the repository root, generated with `git archive` of the commit; the same rule reproduces the 48-file 05ccd09 manifest of 278a7dc exactly) |
| Panel repository / branch | `https://github.com/gaziakgun/fake_srm_ws.git`, `feature/vehicle-shadow-integration` (draft PR #1); record the reviewed commit with `git rev-parse HEAD` |
| XM1 panel checkout | `/home/cav/autoware/src/external/fake_srm_ws`, three packages built into `/home/cav/autoware/install` |

Read-only verification on XM1:

```bash
cd /home/cav/autoware/src/external/cuip_v2x_emergency_yield
git rev-parse HEAD        # 638e2787fa2a279c6661618f8189bae4f30c600a
sha256sum --check --quiet /home/cav/autoware/src/external/fake_srm_ws/deployment/vehicle-shadow-yield-source.sha256 && echo OK
```

Regenerating the manifest (development machine):

```bash
d=$(mktemp -d); git -C <yield-repo> archive 638e2787fa2a279c6661618f8189bae4f30c600a | tar -x -C "$d"
(cd "$d" && ls CMakeLists.txt package.xml config/*.yaml cuip_v2x_emergency_yield/*.py launch/*.py | LC_ALL=C sort | xargs sha256sum)
```

## Exact application sources (observation-only panel evidence, historical)

| Workspace role | Repository | Branch | Required commit |
|---|---|---|---|
| New panel/generator delivery/evaluator/preflight package | `https://github.com/gaziakgun/fake_srm_ws.git` | `feature/vehicle-test-panel` | The commit containing this lock; implementation base `fd2e3fbed442d3d601cbf37a42f4f51251f4b330`; exact panel sources in `panel-source.sha256` |
| Existing generator libraries and action interfaces | same repository | local `main` | `878c15fd814e96698f3d3044886d89e10abdff93` |
| Evaluator's algorithm libraries | `https://github.com/gaziakgun/cuip_v2x_emergency_yield.git` | `feature/ev-pullover` | `69acab6067e5b7c331a4cabd985879f89a74dd9c` (observation-only evidence; the XM1 SHADOW path requires `638e2787fa2a279c6661618f8189bae4f30c600a`, see above) |
| Existing base V2X algorithm underlay | same algorithm repository | `feature/ev-classifier` | `780f28ffad69f248778923c58ca0289b3c6341ab` |

The latter algorithm overlay must win package resolution. The production ROS yield
node and supervisor are not launched from it. Sourcing an overlay supplies libraries
and types; it does not authorize or execute a vehicle deployment profile.

`dependencies.json` records source paths, branches, full Git hashes, resolved module
locations, Python versions and system package versions observed during validation.
`runtime-source.sha256` pins the 50 generator/algorithm Python sources and vehicle
classifier YAML actually used. It deliberately excludes this branch's own changing
sources, which are pinned by the containing commit and `panel-source.sha256`.
Record the full containing commit with `git rev-parse HEAD` after checking out the
reviewed publication revision; do not substitute a moving branch tip. The latest
observation-only report is `validation-summary.json`, with portable test evidence
in `observation-validation/`. The 156-case suite supersedes the 127-case baseline
for panel checks; earlier algorithm/original-panel runs remain historical evidence.

The required Autoware source dependency commits are in `autoware-underlay.repos`:

| Repository path | Commit |
|---|---|
| `core/autoware_adapi_msgs` | `6c3faf2311db65dbd37a78904c9b96edad4b3bbd` |
| `core/autoware_cmake` | `0e0794e034fe1b8fea6e3a0bbcb9d9b8cdba03ad` |
| `core/autoware_core` | `07e78f23905afcbb1f71c30c3d50b50858cc367c` |
| `core/autoware_internal_msgs` | `f5524e501775463f508cdb93fe6aec45e1fb4836` |
| `core/autoware_lanelet2_extension` | `5fadbb76b96083685cb36335c3c28d6554392d7e` |
| `core/autoware_msgs` | `588f00df3acca009ea709a74acd6538897eef424` |
| `core/autoware_utils` | `10d45b89b9902382c56306cf2677b7db9c0846aa` |
| `universe/external/tier4_autoware_msgs` | `b9c385197baf1a2e77f088bea46e7287cd3ec367` |
| `vehicle/pacifica_vehicle` | `052b3347e3292759c8bdf623fc55cbf506c55af4` |

These underlay checkouts are detached at the specified commits; the manifest carries
exact URLs. The existing Autoware installation has unrelated local changes in some
repositories, including native planner/visualization sources. Those changes are not
part of the shadow dependency contract, are not copied here and must not be pushed
or reapplied for this panel. This is a lock for the panel's dependencies, not a
complete reproducibility claim for the vehicle's entire existing Autoware stack.
No CARLA installation is required for the shadow transport tests.

## Workspaces and overlay order

Use native builds on the Pacifica, with the documented paths or a separately
reviewed path adaptation. Worktree `.git` files and symlink-install artifacts are
host-local and must not be copied as deployment artifacts.

1. `/opt/ros/humble`, matching the ROS/Cyclone/lanelet2 versions in the JSON lock.
2. `/home/gazi/cuip_aai_ws/install`, existing Autoware interfaces and lanelet bindings.
3. `/home/gazi/v2x_emergency_ws/install`, existing V2X underlay.
4. `/home/gazi/fake_srm_ws/install`, generator/interfaces from `878c15f`.
5. `/home/gazi/ev_pullover_ws/install`, algorithm package from `69acab6`.
6. `/home/gazi/v2x_emergency_ws/vehicle_panel_ws/install`, the new isolated tools.

For a later clean build, build only the required packages in each appropriate
workspace, after its preceding underlays have been sourced:

```bash
# Existing V2X source checkout pinned to 780f28f:
cd /home/gazi/v2x_emergency_ws
colcon build --symlink-install --packages-select cuip_v2x_emergency_yield
source install/setup.bash

# Generator/action interfaces pinned to 878c15f:
cd /home/gazi/fake_srm_ws
colcon build --symlink-install --packages-select fake_srm_interfaces fake_srm_generator
source install/setup.bash

# Pure algorithm dependency checkout pinned to 69acab6:
cd /home/gazi/ev_pullover_ws
colcon build --symlink-install --packages-select cuip_v2x_emergency_yield
source install/setup.bash
```

Then use the targeted `vehicle_panel_ws` build and exact preflight/startup commands
in `../VEHICLE_TEST_GUIDE.md`. Do not rebuild or replace the existing vehicle's
Autoware installation as part of panel startup. If the required message/binding
versions are unavailable, resolve that dependency mismatch before deployment.

For paths matching this lock, verify unchanged runtime sources:

```bash
cd /home/gazi/v2x_emergency_ws/vehicle_panel_ws/src/fake_srm_ws
sha256sum --check deployment/runtime-source.sha256
sha256sum --check deployment/panel-source.sha256
```

Before running, confirm `ros2 pkg prefix cuip_v2x_emergency_yield` resolves to the
`ev_pullover_ws` overlay, and confirm the real production domain rather than assuming
0. The preflight checks actual message availability, types, QoS and map decoding.
Production runtime ROS parameter overrides are not retrieved by this read-only tool;
provide and identify the exact production algorithm YAML separately.

## Repositories/branches eventually needing publication

Nothing has been pushed. Read-only GitHub inspection on 2026-12-07 showed:

- `fake_srm_ws`: remote `main` is `79fbbbc`. Publish the reviewed
  `feature/vehicle-test-panel` branch, including its documentation tip. Its history
  already includes local `878c15f`, initial vehicle panel `9a93d23`, and the new
  implementation. A separate push of `main` is not required to make the pinned
  generator ancestor reachable.
- `cuip_v2x_emergency_yield`: remote `feature/ev-pullover` does not yet exist. The
  required `69acab6` dependency and that branch need their own review/publication,
  or a separately approved dependency distribution, before a GitHub-only target
  checkout can reproduce the validated environment.
- `cuip_v2x_emergency_yield/feature/ev-classifier` at `780f28f` is already remote.
  No change/push to it or `vehicle-deployment-profile` is required.
- No Autoware fork, vehicle/sensor repository, map repository or production
  deployment-profile update is required by this panel change.

Publishing the dependencies is separate from approving deployment or active testing.
The active interface remains disabled even after publication.
