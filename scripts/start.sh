#!/usr/bin/env bash
set -e
source /mnt/walker-slam/scripts/env.sh
cd "$WALKER_ROOT"
if [ "${1:-all}" = bridge ]; then
  exec python3 scripts/lifecycle.py start bridge
fi
python3 scripts/localization_control.py mapping_start
python3 scripts/lifecycle.py status all
