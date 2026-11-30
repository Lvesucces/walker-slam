#!/usr/bin/env bash
# Source only in navigation child shells; the existing sensor environment is unchanged.
source /mnt/walker-slam/scripts/env.sh
export WALKER_NAV_PREFIX=/mnt/walker-slam/deps/navigation/root
export AMENT_PREFIX_PATH="$WALKER_NAV_PREFIX/opt/ros/humble:${AMENT_PREFIX_PATH:-}"
export CMAKE_PREFIX_PATH="$WALKER_NAV_PREFIX/opt/ros/humble:$WALKER_NAV_PREFIX/usr:${CMAKE_PREFIX_PATH:-}"
export LD_LIBRARY_PATH="$WALKER_NAV_PREFIX/opt/ros/humble/lib:$WALKER_NAV_PREFIX/usr/lib/aarch64-linux-gnu:${LD_LIBRARY_PATH:-}"
export PYTHONPATH="/mnt/walker-slam/deps/navigation/python:${PYTHONPATH:-}"
export MPLCONFIGDIR=/mnt/walker-slam/cache/navigation-matplotlib
