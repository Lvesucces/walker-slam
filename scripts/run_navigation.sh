#!/usr/bin/env bash
set -eo pipefail
root=${WALKER_NAV_ROOT:-/mnt/walker-slam}
if [[ -n "${WALKER_NAV_BACKEND:-}" ]]; then
    backend="$WALKER_NAV_BACKEND"
else
    backend=$(cat "$root/config/navigation-backend")
fi
if [[ "$backend" != "nav2" ]]; then
    echo "Unsupported navigation backend: $backend (only 'nav2' is supported)" >&2
    exit 2
fi
source "$root/scripts/navigation_env.sh"
export WALKER_NATIVE_PREFIX="$root/deps/native-nav2/root"
source "$root/scripts/native_nav2_paths.sh"
source "$root/deps/native-nav2/install/local_setup.bash"
exec python3 -m walker_navigation.node --root "$root" --nav-session-id "$1" --backend nav2
