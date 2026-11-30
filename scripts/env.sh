#!/usr/bin/env bash
# Source in a child shell; never edits vendor setup or the caller's startup files.
export WALKER_ROOT=/mnt/walker-slam
source /home/nvidia/data/param/ros2_setup.bash
export ROS_LOG_DIR="$WALKER_ROOT/logs/ros"
export TMPDIR="$WALKER_ROOT/cache/tmp"
export XDG_CACHE_HOME="$WALKER_ROOT/cache"
export PYTHONPYCACHEPREFIX="$WALKER_ROOT/cache/pycache"
export ROS2CLI_NO_DAEMON=1
export AMENT_PREFIX_PATH="$WALKER_ROOT/deps/root/opt/ros/humble:${AMENT_PREFIX_PATH:-}"
export LD_LIBRARY_PATH="$WALKER_ROOT/deps/root/opt/ros/humble/lib:$WALKER_ROOT/deps/root/usr/lib/aarch64-linux-gnu:${LD_LIBRARY_PATH:-}"
if [ -f "$WALKER_ROOT/install/setup.bash" ]; then source "$WALKER_ROOT/install/setup.bash"; fi
export OMP_NUM_THREADS=2 OPENBLAS_NUM_THREADS=1
