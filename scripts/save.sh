#!/usr/bin/env bash
set -e
source /mnt/walker-slam/scripts/env.sh
exec timeout 15 ros2 service call /walker_slam/save std_srvs/srv/Trigger '{}'
