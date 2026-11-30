#!/usr/bin/env bash
set -e
source /mnt/walker-slam/scripts/env.sh
cd "$WALKER_ROOT"
export MAKEFLAGS=-j2
colcon build --base-paths src/walker_localization --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release
ctest --test-dir build/walker_localization --output-on-failure
