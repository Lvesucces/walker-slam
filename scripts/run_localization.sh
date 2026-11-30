#!/usr/bin/env bash
set -e
source /mnt/walker-slam/scripts/env.sh
exec python3 -B -m walker_localization.node --map-id "$1" --map-fingerprint "$2" --session-id "$3"
