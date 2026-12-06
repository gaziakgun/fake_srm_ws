# fake_srm_ws

SIM / TEST tool for `cuip_v2x_emergency_yield`: a ROS 2 (Humble) action server that drives a
virtual emergency vehicle relative to the live ego pose and publishes fake SRMs (`/v2x/srm`)
and/or BSMs (`/v2x/bsm`). Not for the vehicle software itself; on the vehicle it runs only on
the test laptop (VEHICLE_TEST_PLAN.md).

- `src/fake_srm_interfaces`: action `SimulateEmergencyApproach` (scenarios behind / ahead /
  oncoming / parallel / path / parked, network model, output format, BSM id rotation and drop);
- `src/fake_srm_generator`: the action server, SRM/BSM builders, tests. Details in its README.

```bash
source /opt/ros/humble/setup.bash && source <autoware install>/setup.bash
colcon build --symlink-install && source install/setup.bash
python3 -m pytest -q src/fake_srm_generator/test
ros2 launch fake_srm_generator fake_srm.launch.py ambulance_path_source:=lanelet
```
