# Vehicle Test Panel validation — 2026-12-07

Branch: `feature/vehicle-test-panel`, based on local panel commit `878c15f`.
Worktree: `/home/gazi/v2x_emergency_ws/vehicle_panel_ws/src/fake_srm_ws`.
See `VEHICLE_TEST_GUIDE.md` for architecture, isolation, launch and limitations.
No push, PR, vehicle deployment, Autoware change, map change or freeze-tag change.

## Results

| Check | Result |
|---|---|
| New `vehicle_test_tools` colcon build | PASS |
| New registered package tests | 66 passed, zero failures/errors/skips |
| Existing simulation panel and generator pytest | 107 passed |
| Existing yield/classifier registered files | 34/34 verified, 1,841 pytest cases passed |
| Real DDS/action isolation and negative control test | PASS on localhost domains 210/211 |
| Installed dedicated launch smoke | PASS on empty localhost domains 212/213 |
| Dedicated RViz configuration | Viewer starts; only parameter events and namespaced test markers/TF topics observed on localhost domain 215; viewer stopped |
| Qt frontend | Offscreen construction, parameter controls, mph conversion, disconnected lock and absence of vehicle-control buttons passed |
| Protected worktrees/refs | Original simulation, yield and classifier checkouts unchanged; no old tags or deployment branch moved |

The full baseline colcon invocation passed 33 suites but its four-case ROS suite
refused setup because the invoking shell omitted the required explicit domain 128.
Only that suite was rerun with `ROS_DOMAIN_ID=128`, and passed. Per-file result XML
then verified all 34 registered files and all 1,841 pytest cases have zero errors,
failures or skips. The final `colcon test-result` reports 1,842 entries: 1,841 cases
plus the single CTest wrapper in the targeted rerun. It is not a second full run.
The earlier environment failure is retained in the evidence directory.

Evidence directory:
`/home/gazi/v2x_emergency_ws/validation/vehicle_test_panel_20261207/`

- `vehicle_build.log`, `vehicle_colcon.log`, `vehicle_colcon_results.log`.
- `simulation_panel_pytest.log`, `simulation_panel.xml`.
- `yield_colcon.log`, `yield_ros_retest.log`, `yield_colcon_results.log`.
- `yield_registration.json`: exact 34 registered source files and per-file counts.
- `yield_full_registration_first.xml`, `yield_environment_failure.log`.
- `launch_smoke.log`: dedicated installed launch and clean shutdown.

The new package's authoritative final test XML is
`/home/gazi/v2x_emergency_ws/vehicle_panel_ws/build/vehicle_test_tools/pytest.xml`.
Earlier exploratory pytest outputs in the evidence directory predate final cases;
the final colcon result above is authoritative.

## Isolation verification

The live-domain ingress was observed with zero publishers, zero service clients
and zero service servers after initialization. The shadow backend had no service
clients and only fixed test publishers plus its local parameter events. Attempts
to create a production publisher, a live service/client or a stop-release client
raised `PermissionError`.

The integration fixture exposed localization/routing/engagement/resume/stop-release
services and watched production V2X/control/velocity/lateral topics. No service was
called and no production publication occurred. Synthetic observations were received
only on the isolated namespace in the separate DDS domain.

Tests exercised SRM only, BSM only and both with actual decoding and ROS transport;
accepted goals, duplicate rejection, actual action cancellation status, no further
publication after cancellation, marker deletion, bounded duration, stale localization,
panel lease expiry, backend shutdown and unknown-domain-bridge termination.
Mode/shared-domain/remap requests are rejected independently of frontend controls.
Only test visualizations and pure in-process test tracks are cleared; no existing
production hold, watchdog or requester stop is touched.

This does not prove cryptographic resistance to a malicious participant impersonating
allowlisted node names. It proves the implemented application's outbound surface,
fixed domain separation, loopback transport and fail-closed graph/input checks.
No physical vehicle or radio/infrastructure test was performed.

## Disabled or unverified functionality

- Both behind-with/without-eligible-shoulder presets are explicitly blocked until
  fresh occupancy and the complete shoulder eligibility/limits pipeline are available.
  Native feasibility, selected-shoulder highlighting and shadow steering factors
  remain unassessed. Production values can only be viewed read-only.
- Real vehicle binary-map/projector/route ingestion remains a deployment prerequisite;
  the integration fixture uses deterministic decoded map geometry. Conversion uses
  the existing inspected Autoware binding, with no fallback to hardcoded coordinates.
- Only TransverseMercator/WGS84 and fresh wall-clock map-frame odometry are supported.
  Geometry is horizontal, with virtual altitude held at the current ego altitude.
- Oncoming/crossing require a suitable explicit target lanelet. No automatic
  intersection selector, custom sequence or straight map-end extrapolation is enabled.
- Hypothetical autonomous readiness is exposed in shadow policy assumptions. No
  successful physical stop/hold/return/resume is fabricated or executed.
- No active-control mode is implemented or approved by this work.

## Files

All changes are additions; existing simulation package sources/launches/configs are
unchanged. The commit adds:

- `VEHICLE_TEST_GUIDE.md`, `VEHICLE_TEST_RESULTS.md`.
- `src/vehicle_test_tools/package.xml`, `setup.py`, `setup.cfg`, resource marker.
- `src/vehicle_test_tools/launch/vehicle_test_generator.launch.py`.
- `src/vehicle_test_tools/vehicle_test_tools/`: `__init__.py`, `policy.py`, `model.py`,
  `shadow.py`, `backend.py`, `panel.py`.
- `src/vehicle_test_tools/test/`: `conftest.py`, `test_model.py`, `test_ros_boundary.py`,
  `test_surface.py`.
- `tools/vehicle_test_panel/`: `env.sh`, `run_vehicle_test_backend.sh`,
  `run_vehicle_test_panel.sh`, `run_vehicle_test_rviz.sh`, `shadow.rviz`.

Local commit summary: add a separate shadow-only vehicle panel, bounded live-relative
observation generator, pure algorithm evaluation, fixed DDS isolation, lifecycle
checks, test-only RViz and operator documentation. Use `git log -1 --oneline` in this
worktree for the exact local commit. No remote operations are part of this task.
