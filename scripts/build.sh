#!/usr/bin/env bash
set -e
cd /mnt/walker-slam
source scripts/env.sh
bash scripts/build_native.sh
if [ ! -d src/FAST_LIO/.git ]; then
  git clone --branch ROS2 --single-branch https://github.com/hku-mars/FAST_LIO.git src/FAST_LIO
  git -C src/FAST_LIO checkout cc3c9e8b1469b33b8072764d6db2348ed6dc597f
  git -C src/FAST_LIO submodule update --init
fi
test "$(git -C src/FAST_LIO rev-parse HEAD)" = cc3c9e8b1469b33b8072764d6db2348ed6dc597f
test "$(git -C src/FAST_LIO/include/ikd-Tree rev-parse HEAD)" = e2e3f4e9d3b95a9e66b1ba83dc98d4a05ed8a3c4
if git -C src/FAST_LIO apply --reverse --check "$WALKER_ROOT/patches/fastlio-walker.patch" 2>/dev/null; then
  echo 'FAST-LIO patch already applied'
else
  git -C src/FAST_LIO apply --check "$WALKER_ROOT/patches/fastlio-walker.patch"
  git -C src/FAST_LIO apply "$WALKER_ROOT/patches/fastlio-walker.patch"
fi
export MAKEFLAGS=-j2
colcon build --base-paths src/FAST_LIO src/livox_ros_driver2 src/walker_mapping --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
