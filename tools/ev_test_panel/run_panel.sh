#!/bin/bash
# SIM ONLY: EV classifier test panel for /home/gazi/ev_classifier_work/MANUAL_RUN.md.
source /opt/ros/humble/setup.bash
source /home/gazi/cuip_aai_ws/install/setup.bash
source /home/gazi/v2x_emergency_ws/install/setup.bash
source /home/gazi/fake_srm_ws/install/setup.bash
export ROS_DOMAIN_ID=0 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
unset CYCLONEDDS_URI
exec python3 "$(dirname "$(readlink -f "$0")")/ev_test_panel.py" "$@"
