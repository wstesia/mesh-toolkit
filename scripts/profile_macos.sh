#!/usr/bin/env bash
# Profile the mesh loaders on macOS and check the test suite for memory errors and leaks.
#   CPU profile: `sample` (statistical sampler, the macOS counterpart of `perf record`)
#   Allocations: bench_load counts every operator new call
#   Memory errors: AddressSanitizer + UndefinedBehaviorSanitizer build; leaks: `leaks --atExit`
# Usage: scripts/profile_macos.sh   (OUT=/some/dir to choose where files and profiles go)
set -euo pipefail
cd "$(dirname "$0")/.."
OUT=${OUT:-/tmp/meshkit-profile}
mkdir -p "$OUT"

cmake -S . -B build-prof -G Ninja -DCMAKE_BUILD_TYPE=RelWithDebInfo >/dev/null
cmake --build build-prof
./build-prof/meshgen torus 1000 1000 "$OUT/torus_2M.stl"
./build-prof/meshgen torus 1000 1000 "$OUT/torus_2M.obj"
./build-prof/meshgen torus 500 500 "$OUT/torus_500k_ascii.stl" --ascii

for f in torus_2M.stl torus_2M.obj torus_500k_ascii.stl; do
  for version in legacy current; do
    ./build-prof/bench_load "$OUT/$f" --only "$version" --loop 6 >/dev/null &
    pid=$!
    sleep 1.5
    sample "$pid" 3 -mayDie -file "$OUT/$version-$f.txt" >/dev/null 2>&1
    wait "$pid"
    echo "== $version $f: hottest functions (self samples), full profile in $OUT/$version-$f.txt"
    awk '/Sort by top of stack/{p=1} p' "$OUT/$version-$f.txt" | sed -n 2,6p
  done
done

./build-prof/bench_load "$OUT/torus_2M.stl" "$OUT/torus_2M.obj" "$OUT/torus_500k_ascii.stl"

cmake -S . -B build-asan -G Ninja -DCMAKE_BUILD_TYPE=Debug -DMESHKIT_SANITIZE=ON >/dev/null
cmake --build build-asan
./build-asan/meshkit_tests --gtest_brief=1
leaks --atExit -- ./build-prof/meshkit_tests --gtest_brief=1 | grep -E "leaks for"
