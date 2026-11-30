#!/usr/bin/env bash
# Layer the pinned Humble libraries into the caller's existing ROS domain.
walker_ros_prefix="$WALKER_NATIVE_PREFIX/opt/ros/humble"
export AMENT_PREFIX_PATH="$walker_ros_prefix:${AMENT_PREFIX_PATH:-}"
export CMAKE_PREFIX_PATH="$walker_ros_prefix:$WALKER_NATIVE_PREFIX/usr:${CMAKE_PREFIX_PATH:-}"
export LD_LIBRARY_PATH="$walker_ros_prefix/lib:$WALKER_NATIVE_PREFIX/usr/lib/aarch64-linux-gnu:$WALKER_NATIVE_PREFIX/lib/aarch64-linux-gnu:${LD_LIBRARY_PATH:-}"
export PYTHONPATH="$walker_ros_prefix/local/lib/python3.10/dist-packages:$walker_ros_prefix/lib/python3.10/site-packages:${PYTHONPATH:-}"
export PKG_CONFIG_PATH="$walker_ros_prefix/lib/pkgconfig:$WALKER_NATIVE_PREFIX/usr/lib/aarch64-linux-gnu/pkgconfig:${PKG_CONFIG_PATH:-}"
export PATH="$walker_ros_prefix/bin:$PATH"
unset walker_ros_prefix
