#!/usr/bin/env bash
# The same profiling on Linux with perf and Valgrind.
# NOTE: written for a Linux machine or CI and not run on the development machine (macOS on Apple
# Silicon has neither tool).
# Usage: scripts/profile_linux.sh   (OUT=/some/dir to choose where files and profiles go)
set -euo pipefail
cd "$(dirname "$0")/.."
OUT=${OUT:-/tmp/meshkit-profile}
mkdir -p "$OUT"

cmake -S . -B build-prof -DCMAKE_BUILD_TYPE=RelWithDebInfo -DCMAKE_CXX_FLAGS="-fno-omit-frame-pointer" >/dev/null
cmake --build build-prof -j
./build-prof/meshgen torus 1000 1000 "$OUT/torus_2M.stl"
./build-prof/meshgen torus 1000 1000 "$OUT/torus_2M.obj"

# CPU: where the first-version loader spends its time
perf record -g -o "$OUT/perf.data" -- ./build-prof/bench_load "$OUT/torus_2M.stl" --only legacy --loop 5
perf report -i "$OUT/perf.data" --stdio --no-children | head -60

# Heap: allocation profile of one load (massif) and per-function costs (callgrind)
valgrind --tool=massif --massif-out-file="$OUT/massif.out" \
  ./build-prof/bench_load "$OUT/torus_2M.obj" --only legacy --loop 0.1
ms_print "$OUT/massif.out" | head -40
valgrind --tool=callgrind --callgrind-out-file="$OUT/callgrind.out" \
  ./build-prof/bench_load "$OUT/torus_2M.stl" --only current --loop 0.1
callgrind_annotate "$OUT/callgrind.out" | head -40

# Memory errors and leaks in the test suite
valgrind --error-exitcode=1 --leak-check=full ./build-prof/meshkit_tests --gtest_brief=1
