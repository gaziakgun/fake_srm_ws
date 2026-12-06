#!/bin/bash
# SIM ONLY: PyQt client of the ev_test_runner backend (MANUAL_RUN.md test panel).
# Start the backend first: ros2 launch ev_test_tools ev_test_runner.launch.py
source /opt/ros/humble/setup.bash
source /home/gazi/cuip_aai_ws/install/setup.bash
source /home/gazi/v2x_emergency_ws/install/setup.bash
source /home/gazi/fake_srm_ws/install/setup.bash
export ROS_DOMAIN_ID=0 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
unset CYCLONEDDS_URI
exec ros2 run ev_test_tools ev_test_qt_panel "$@"
