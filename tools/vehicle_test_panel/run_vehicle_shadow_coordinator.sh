#!/usr/bin/env bash
# Step 2. Passive SHADOW coordinator in the localhost replica domain 192; DDS variables are set
# for this process only.
# Usage: run_vehicle_shadow_coordinator.sh <vehicle_domain> <vehicle_model> [--hypothetical]
#   --hypothetical: the real coordinator also reports, separately and never executed, what it
#   would recommend if autonomous control were active (vehicle stays in MANUAL). Use the same
#   flag for run_vehicle_shadow_backend.sh.
set -eo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/vehicle_shadow_common.sh"
[ -n "$2" ] || { echo "usage: $0 <vehicle_domain> <vehicle_model> [--hypothetical]"; exit 2; }
case "${3:-}" in
  "") hypothetical=false ;;
  --hypothetical) hypothetical=true ;;
  *) echo "usage: $0 <vehicle_domain> <vehicle_model> [--hypothetical]"; exit 2 ;;
esac
export ROS_DOMAIN_ID=192 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
unset CYCLONEDDS_URI
exec ros2 launch vehicle_test_tools vehicle_shadow_coordinator.launch.py \
  vehicle_domain:="$1" vehicle_model:="$2" replica_domain:=192 shadow_domain:=191 \
  hypothetical_evaluation:="$hypothetical"
