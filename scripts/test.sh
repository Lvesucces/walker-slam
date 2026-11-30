#!/usr/bin/env bash
set -e
ulimit -c 0
source /mnt/walker-slam/scripts/env.sh
bash /mnt/walker-slam/scripts/build_native.sh
cd "$WALKER_ROOT"
mkdir -p build/tests
g++ -std=c++14 -Isrc/walker_core/include tests/test_point_time.cpp -o build/tests/point_time
g++ -std=c++14 -Isrc/walker_core/include tests/test_compact_cloud.cpp -o build/tests/compact_cloud
build/tests/compact_cloud
build/tests/point_time
g++ -std=c++14 -I/usr/include/eigen3 -Isrc/walker_core/include tests/test_gravity.cpp -o build/tests/gravity
build/tests/gravity
python3 scripts/test_empty_imu.py
python3 -m unittest discover -s tests -v
