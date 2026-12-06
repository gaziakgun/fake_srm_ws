# EV classifier test panel (SIM ONLY)

A button panel for `/home/gazi/ev_classifier_work/MANUAL_RUN.md` (ev-classifier-freeze-2),
for the planning simulator only. Start it with:

```bash
/home/gazi/ev_classifier_work/panel/run_panel.sh
```

`~/ev_classifier_work/panel` is a symlink to this directory. The script sources the workspaces itself.
It uses only PyQt5 and rclpy, both already installed.

## Safety lock
Only Start Sim / Yield / Generator, Stop and Shutdown work without the lock. Every other button is
refused (and re-checked before each command) unless all of these hold:
- `simple_planning_simulator` is running;
- no vehicle or bridge node is present (`pacmod`, `vehicle_interface`, `carla`, `socketcan`, ...);
- the local `emergency_yield` process was started with `--params-file .../sim_ev_classifier.yaml`;
- its status reports the classifier and Move Over enabled (Move Over is on only in the sim profile).

The panel itself only subscribes; it publishes nothing. Every action runs a MANUAL_RUN.md
command verbatim (`commands.py`). At start the panel checks that each command still appears in
MANUAL_RUN.md and logs any mismatch.

## Files
- `commands.py`: the commands and scenario table.
- `ros_monitor.py`: subscriptions, graph checks, the lock.
- `checks.py`: automatic PASS/FAIL against the fail criteria. Criteria the panel cannot judge
  from topics are marked "check manually".
- `ev_test_panel.py`: the UI and the scenario runner.

Logs go to `~/.cache/ev_test_panel/panel.log`. T1–T3 open gnome-terminal windows; Shutdown all
closes them.

## Test hook
`run_panel.sh --script start,a,f1,shutdown --shots DIR` clicks those buttons in order, takes
screenshots, then exits. In script mode, leftovers are reported but not killed.
