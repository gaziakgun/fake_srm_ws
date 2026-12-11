#!/usr/bin/env bash
# Step 4. Existing GUI, shadow domain only, bound to the reserved station of the test input.
set -eo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/vehicle_shadow_common.sh"
export ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_DOMAIN_ID=191
unset CYCLONEDDS_URI
exec ros2 run vehicle_test_tools vehicle_test_panel --live-domain 192 --shadow-domain 191 --station-id 0xf0000001
