#!/usr/bin/env bash
# Physical-vehicle SHADOW scripts: the caller has already sourced ROS 2, the vehicle's Autoware,
# cuip_v2x_emergency_yield and this workspace. Nothing here sources files or edits configuration.
for pkg in vehicle_test_tools cuip_v2x_emergency_yield fake_srm_generator; do
  python3 -c "import $pkg" 2>/dev/null || { echo "Missing $pkg: source the overlays first (see deployment/VEHICLE_SHADOW_INTEGRATION.md)"; exit 2; }
done
