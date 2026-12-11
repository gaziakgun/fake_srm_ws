#!/usr/bin/env bash
# Step 3. Existing generator backend + evaluator with the vehicle-shadow delivery (test domains only).
# Usage: run_vehicle_shadow_backend.sh <vehicle_domain> [log_root] [--hypothetical]
#   --hypothetical must match the coordinator (both verify the same test input). Each scenario's
#   log directory holds samples.jsonl, real_coordinator_status.jsonl,
#   independent_evaluator.jsonl and comparison.json.
set -eo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/vehicle_shadow_common.sh"
usage="usage: $0 <vehicle_domain> [log_root] [--hypothetical]"
[ -n "$1" ] || { echo "$usage"; exit 2; }
vehicle_domain="$1"; shift
log_root="$HOME/vehicle_shadow_runs"; hypothetical=false
for arg in "$@"; do
  case "$arg" in
    --hypothetical) hypothetical=true ;;
    -*) echo "$usage"; exit 2 ;;
    *) log_root="$arg" ;;
  esac
done
export ROS_DOMAIN_ID=191 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
unset CYCLONEDDS_URI
exec ros2 launch vehicle_test_tools vehicle_test_vehicle_shadow.launch.py vehicle_domain:="$vehicle_domain" \
  replica_domain:=192 shadow_domain:=191 \
  log_root:="$log_root" hypothetical_evaluation:="$hypothetical"
