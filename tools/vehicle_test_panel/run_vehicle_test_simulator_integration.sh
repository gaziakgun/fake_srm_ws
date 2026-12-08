#!/usr/bin/env bash
set -eo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/env.sh"
exec ros2 launch vehicle_test_tools vehicle_test_simulator_integration.launch.py "$@"
