#!/usr/bin/env bash
# BENCH ONLY — NO PHYSICAL VEHICLE. Development machine only (H2 S3/S4 stop-bridge bench).
# Starts the isolated bench stack (real vehicle_cmd_gate + simulated plant in the EMULATED vehicle domain 143,
# complete coordinator + supervisor + both per-source stop bridges + S2 relay, replica 144, backend + evaluator in
# shadow 145) and then the existing panel in bench mode. Closing the panel stops the stack (by its recorded PIDs).
# Never on the vehicle: every component refuses domains outside [128,232] and any custom DDS configuration.
set -eo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/vehicle_shadow_common.sh"
log_dir="${1:-$HOME/stop_bridge_bench_runs/$(date +%Y%m%d_%H%M%S)}"
export ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_DOMAIN_ID=143
unset CYCLONEDDS_URI FASTRTPS_DEFAULT_PROFILES_FILE ROS_DISCOVERY_SERVER
mkdir -p "$log_dir"
ros2 run vehicle_test_tools vehicle_test_bench_stack --log-dir "$log_dir" \
  --vehicle-domain 143 --replica-domain 144 --shadow-domain 145 > "$log_dir/stack.out" 2>&1 &
stack=$!
trap 'kill -INT $stack 2>/dev/null; wait $stack' EXIT
echo "[bench] BENCH ONLY — NO PHYSICAL VEHICLE: starting the stack (log $log_dir/stack.out) ..."
for _ in $(seq 120); do
  grep -q 'panel:' "$log_dir/stack.out" 2>/dev/null && break
  kill -0 $stack 2>/dev/null || { cat "$log_dir/stack.out"; exit 1; }
  sleep 1
done
grep -q 'panel:' "$log_dir/stack.out" || { echo "[bench] stack did not come up"; exit 1; }
ROS_DOMAIN_ID=145 ros2 run vehicle_test_tools vehicle_test_panel --live-domain 144 --shadow-domain 145 \
  --station-id 0xf0000001 --bench-vehicle-domain 143
