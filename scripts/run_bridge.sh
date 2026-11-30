#!/usr/bin/env bash
set -e
source /mnt/walker-slam/scripts/env.sh
export AMENT_PREFIX_PATH="$WALKER_ROOT/deps/foxglove-legacy:$AMENT_PREFIX_PATH"
export LD_LIBRARY_PATH="$WALKER_ROOT/deps/foxglove-legacy/lib:$LD_LIBRARY_PATH"
exec "$WALKER_ROOT/deps/foxglove-legacy/lib/foxglove_bridge/foxglove_bridge" --ros-args --params-file "$WALKER_ROOT/config/bridge.yaml" -r __node:=walker_foxglove_bridge --disable-rosout-logs --disable-external-lib-logs
