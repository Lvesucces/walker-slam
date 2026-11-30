#!/usr/bin/env bash
# Download/extract only; no global package writes. Existing apt metadata is used.
set -e
ROOT=/mnt/walker-slam
mkdir -p "$ROOT/deps/debs" "$ROOT/deps/root" "$ROOT/cache/tmp"
export TMPDIR="$ROOT/cache/tmp"
cd "$ROOT/deps/debs"
for package in 'libwebsocketpp-dev=0.8.2-4' 'libasio-dev=1:1.18.1-1' 'ros-humble-rosx-introspection=2.3.0-1jammy.20260910.002055'; do
  apt download "$package"
done
for package in libwebsocketpp*.deb libasio*.deb ros-humble-rosx*.deb; do dpkg-deb -x "$package" "$ROOT/deps/root"; done
cd "$ROOT"
if [ ! -d deps/foxglove-src/.git ]; then git clone https://github.com/foxglove/ros-foxglove-bridge.git deps/foxglove-src; fi
git -C deps/foxglove-src checkout e4af8e156b99bdb51135a0612d97436cc355049f
source scripts/env.sh
export CMAKE_PREFIX_PATH="$ROOT/deps/root/opt/ros/humble:$ROOT/deps/root/usr:${CMAKE_PREFIX_PATH:-}"
export CPLUS_INCLUDE_PATH="$ROOT/deps/root/usr/include:${CPLUS_INCLUDE_PATH:-}"
cmake -S deps/foxglove-src -B deps/foxglove-build -DCMAKE_INSTALL_PREFIX="$ROOT/deps/foxglove-legacy" -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release
cmake --build deps/foxglove-build -j2
cmake --install deps/foxglove-build
