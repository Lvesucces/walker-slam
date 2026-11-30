#!/usr/bin/env bash
set -e
source /mnt/walker-slam/scripts/navigation_env.sh
exec python3 -m walker_navigation.node --nav-session-id "$1"
