#!/usr/bin/env bash
set -euo pipefail
# Foreground project daemon. Starting it checks status only; it never starts a walk.
export PYTHONDONTWRITEBYTECODE=1
exec python3 -u -B /mnt/walker-slam/execution/execution_service.py "$@"
