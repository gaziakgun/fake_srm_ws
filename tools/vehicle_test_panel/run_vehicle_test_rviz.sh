#!/usr/bin/env bash
set -eo pipefail
VEHICLE_PANEL_TOOLS=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
source "$VEHICLE_PANEL_TOOLS/env.sh"
export ROS_DOMAIN_ID=${VEHICLE_TEST_SHADOW_DOMAIN:-191}
exec rviz2 -d "$VEHICLE_PANEL_TOOLS/shadow.rviz" --ros-args -r __node:=vehicle_test_rviz --disable-rosout-logs -r /tf:=/v2x_vehicle_test/tf -r /tf_static:=/v2x_vehicle_test/tf_static -r /clock:=/v2x_vehicle_test/clock
