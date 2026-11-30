#!/usr/bin/env bash
set -eo pipefail
root=${WALKER_NAV_ROOT:-/mnt/walker-slam}
if [[ -n "${WALKER_NAV_BACKEND:-}" ]]; then
    backend="$WALKER_NAV_BACKEND"
else
    backend=$(cat "$root/config/navigation-backend")
fi
case "$backend" in
    nav2)
        source "$root/scripts/navigation_env.sh"
        export WALKER_NATIVE_PREFIX="$root/deps/native-nav2/root"
        source "$root/scripts/native_nav2_paths.sh"
        source "$root/deps/native-nav2/install/local_setup.bash"
        ;;
    legacy)
        source "$root/scripts/navigation_env.sh"
        exec python3 -m walker_navigation.node --root "$root" --nav-session-id "$1"
        ;;
    *) echo "Unknown navigation backend: $backend" >&2; exit 2 ;;
esac
exec python3 -m walker_navigation.node --root "$root" --nav-session-id "$1" --backend "$backend"
