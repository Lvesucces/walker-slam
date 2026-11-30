#!/usr/bin/env bash
set -e
source /mnt/walker-slam/scripts/env.sh
export PYTHONPATH="$WALKER_ROOT/src/walker_mapping:${PYTHONPATH:-}"
exec python3 -m walker_mapping.filter_node
