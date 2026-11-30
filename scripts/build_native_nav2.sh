#!/usr/bin/env bash
set -eo pipefail
root=/mnt/walker-slam
cd "$root"
source scripts/navigation_env.sh
export WALKER_NATIVE_PREFIX="$root/deps/native-nav2/root"
source scripts/native_nav2_paths.sh
export MAKEFLAGS=-j2
colcon --log-base "$root/deps/native-nav2/log" build --base-paths src/walker_navigation \
    --build-base "$root/deps/native-nav2/build" --install-base "$root/deps/native-nav2/install" \
    --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release
