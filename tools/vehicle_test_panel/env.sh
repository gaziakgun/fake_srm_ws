#!/usr/bin/env bash
# Source only; changes this shell's environment, never Autoware configuration files.
source /opt/ros/humble/setup.bash
source /home/gazi/cuip_aai_ws/install/setup.bash
source /home/gazi/v2x_emergency_ws/install/setup.bash
source /home/gazi/fake_srm_ws/install/setup.bash
source /home/gazi/ev_pullover_ws/install/setup.bash
source /home/gazi/v2x_emergency_ws/vehicle_panel_ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_LOCALHOST_ONLY=1
unset CYCLONEDDS_URI
