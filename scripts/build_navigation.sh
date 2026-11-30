#!/usr/bin/env bash
set -eo pipefail
source /mnt/walker-slam/scripts/navigation_env.sh
cd /mnt/walker-slam
export MAKEFLAGS=-j2
colcon build --base-paths src/walker_navigation --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release -DWALKER_NATIVE_NAV2=OFF
