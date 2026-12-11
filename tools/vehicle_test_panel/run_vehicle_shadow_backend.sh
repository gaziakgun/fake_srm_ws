#!/usr/bin/env bash
# Step 3. Existing generator backend + evaluator with the vehicle-shadow delivery (test domains only).
# Usage: run_vehicle_shadow_backend.sh <vehicle_domain> [log_root]
set -eo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/vehicle_shadow_common.sh"
[ -n "$1" ] || { echo "usage: $0 <vehicle_domain> [log_root]"; exit 2; }
export ROS_DOMAIN_ID=191 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
unset CYCLONEDDS_URI
exec ros2 launch vehicle_test_tools vehicle_test_vehicle_shadow.launch.py vehicle_domain:="$1" \
  replica_domain:=192 shadow_domain:=191 \
  log_root:="${2:-$HOME/vehicle_shadow_runs}"
