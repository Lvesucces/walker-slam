#!/usr/bin/env bash
set -e
cd /mnt/walker-slam
exec python3 scripts/localization_control.py stop_all
