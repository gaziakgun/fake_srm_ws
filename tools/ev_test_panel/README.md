# EV classifier test panel (SIM ONLY)

A test panel for `/home/gazi/ev_classifier_work/MANUAL_RUN.md` (ev-classifier-freeze-2), for the
planning simulator only.

## Architecture
- **Backend `ev_test_runner`** (package `src/ev_test_tools`). All the logic lives here:
  - the safety lock, re-checked before every action;
  - the scenario automation (a–g and Run all);
  - the operator actions, Stop and Shutdown;
  - PASS/FAIL;
  - the MANUAL_RUN.md commands, verbatim.

  It exposes `std_srvs/Trigger` services under `/ev_test/` and publishes JSON status on
  `/ev_test/status` and `/ev_test/scenarios`. It is independent of RViz.
- **RViz panel** (package `src/ev_test_panel_rviz`, class `ev_test_panel_rviz/EvTestPanel`).
  Thin: it renders the status and calls the services. It never runs commands itself.
  `~/ev_classifier_work/rviz/v2x_verify.rviz` loads it.
- **PyQt client** (`ros2 run ev_test_tools ev_test_qt_panel`, or `run_panel.sh`). The same thin
  client, plus Start Sim, Shutdown all (including the sim), Kill leftovers and the 60 s plot.

## Safety lock
Only the Start, Stop, Shutdown and Kill leftovers actions work without the lock. Every other
action is refused, and re-checked before each command, unless all of these hold:
- `ROS_DOMAIN_ID` is 0;
- `simple_planning_simulator` is running;
- no vehicle or bridge node is present;
- the local `emergency_yield` process was started with `--params-file .../sim_ev_classifier.yaml`;
- its status reports the classifier and Move Over enabled.

## Start sequence
1. Backend: `/home/gazi/ev_classifier_work/panel/run_backend.sh`
2. Sim: the T1 command of MANUAL_RUN.md. Its rviz config shows the panel. Alternatively, use
   Start Sim in the PyQt client.
3. In the panel: Start Yield+Supervisor, Start Generator, then the scenarios.

Logs: `~/.cache/ev_test_panel/runner.log`. Tests: `colcon test --packages-select ev_test_tools`.
