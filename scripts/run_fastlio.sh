#!/usr/bin/env bash
set -e
source /mnt/walker-slam/scripts/env.sh
exec "$WALKER_ROOT/install/fast_lio/lib/fast_lio/fastlio_mapping" --ros-args --params-file "$WALKER_ROOT/config/fastlio.yaml" -r __node:=walker_fastlio -r __ns:=/walker_slam -r /tf:=/walker_slam/tf -r /tf_static:=/walker_slam/tf_static -r /livox/lidar:=/walker_slam/lidar_filtered -p use_sim_time:=false --disable-rosout-logs --disable-external-lib-logs
