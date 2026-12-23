#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")"

profile=${1:-full}
build=${BUILD_DIR:-build}
out=${RESULT_DIR:-$build/results}
export OMP_NUM_THREADS=1 OMP_THREAD_LIMIT=1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST

# Freeze inputs before building so every checker receives the same cases.
mkdir -p "$out"
cp "${MATRIX:-matrix.json}" "$out/matrix.json"
python3 tools/matrix.py "$profile" "$out/matrix.json" > "$out/cases.txt"

cmake -S . -B "$build" -DCMAKE_BUILD_TYPE=Release -DNAV2_SRC="${NAV2_SRC:?Path to Nav2 source required}"
cmake --build "$build" -j 2
ctest --test-dir "$build" --output-on-failure

# Publish the CSV only when every pose and trajectory agrees with Nav2.
"$build/collision_bench" "$out/cases.txt" "$out/raw.tmp" 2>"$out/nav2.log" || {
  tail -30 "$out/nav2.log" >&2
  exit 1
}
mv "$out/raw.tmp" "$out/raw.csv"
python3 tools/summarize.py "$out" > "$out/report.md"
python3 tools/html_report.py "$out"
head -16 "$out/report.md"

{
  uname -m
  c++ --version | head -1
  echo "profile=$profile OMP_NUM_THREADS=$OMP_NUM_THREADS"
  sha256sum "$out/matrix.json" src/* include/*.hpp checkers/*.cpp checkers/*/*.hpp \
    tools/*.py tests/*.cpp CMakeLists.txt
} >> "$out/environment.txt"
