#!/usr/bin/env bash
# Full coordinated reset: no partial EKF reset with an old voxel/grid state.
set -e
source /mnt/walker-slam/scripts/env.sh
cd "$WALKER_ROOT"
exec python3 scripts/localization_control.py mapping_reset
