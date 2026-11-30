#!/usr/bin/env bash
set -e
cd /mnt/walker-slam
mkdir -p build/native
g++ -std=c++14 -O3 -fPIC -shared src/walker_core/src/raytrace.cpp -o build/native/libwalker_grid.so.tmp
mv build/native/libwalker_grid.so.tmp build/native/libwalker_grid.so
