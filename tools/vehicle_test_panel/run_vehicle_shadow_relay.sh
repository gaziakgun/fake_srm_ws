#!/usr/bin/env bash
# Step 1. Run in the vehicle operator's UNMODIFIED shell (ROS_DOMAIN_ID / RMW / CYCLONEDDS_URI
# exactly as Autoware uses them). Replica domain is fixed at 192, shadow at 191.
# Usage: run_vehicle_shadow_relay.sh <vehicle_domain>
set -eo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/vehicle_shadow_common.sh"
[ -n "$1" ] || { echo "usage: $0 <vehicle_domain>"; exit 2; }
exec python3 -m vehicle_test_tools.vehicle_context_relay --vehicle-domain "$1" --replica-domain 192 --shadow-domain 191
