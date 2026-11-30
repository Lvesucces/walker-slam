#!/usr/bin/env bash
# Source in the isolated board workspace before building or running offline replay.
export WALKER_NATIVE_WORKSPACE=/mnt/walker-slam/.runtime/native-nav2-dev
export WALKER_NATIVE_PREFIX="$WALKER_NATIVE_WORKSPACE/deps/root"
export ROS_LOG_DIR="$WALKER_NATIVE_WORKSPACE/logs/ros"
export ROS_HOME="$WALKER_NATIVE_WORKSPACE/cache/ros"
export COLCON_HOME="$WALKER_NATIVE_WORKSPACE/cache/colcon"
export XDG_CACHE_HOME="$WALKER_NATIVE_WORKSPACE/cache"
export PYTHONPYCACHEPREFIX="$XDG_CACHE_HOME/pycache"
export TMPDIR="$XDG_CACHE_HOME/tmp"
mkdir -p "$ROS_LOG_DIR" "$ROS_HOME" "$COLCON_HOME" "$TMPDIR" || return 1
# The Humble underlay references unset variables even in a fresh shell.
case "$-" in
    *u*) set +u; _walker_native_restore_u=1 ;;
    *) _walker_native_restore_u=0 ;;
esac
_walker_native_source_rc=0
source /opt/ros/humble/setup.bash || _walker_native_source_rc=$?
if [[ "$_walker_native_restore_u" == 1 ]]; then set -u; fi
unset _walker_native_restore_u
if (( _walker_native_source_rc )); then return "$_walker_native_source_rc"; fi
unset _walker_native_source_rc
export ROS_DOMAIN_ID="${WALKER_NATIVE_DOMAIN_ID:-86}"
if [[ ! "$ROS_DOMAIN_ID" =~ ^[1-9][0-9]*$ ]] || (( ROS_DOMAIN_ID > 101 )); then
    echo "Expected an isolated ROS domain from 1 to 101." >&2
    return 1
fi
unset FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE ROS_DISCOVERY_SERVER CYCLONEDDS_URI
export ROS_LOCALHOST_ONLY=1 ROS2CLI_NO_DAEMON=1
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export OMP_NUM_THREADS=2 OPENBLAS_NUM_THREADS=1
source "$(dirname "${BASH_SOURCE[0]}")/native_nav2_paths.sh"
