#!/usr/bin/env bash
# Optional. Existing read-only RViz layout on the shadow domain.
set -eo pipefail
TOOLS=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
source "$TOOLS/vehicle_shadow_common.sh"
export ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_DOMAIN_ID=191
unset CYCLONEDDS_URI
exec rviz2 -d "$TOOLS/shadow.rviz" --ros-args -r __node:=vehicle_test_rviz --disable-rosout-logs -r /tf:=/v2x_vehicle_test/tf -r /tf_static:=/v2x_vehicle_test/tf_static -r /clock:=/v2x_vehicle_test/clock
