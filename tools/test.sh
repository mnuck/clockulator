#!/usr/bin/env bash
# Compile and run host unit tests and accelerometer trace replays against the
# exact production GestureEngine and DialController sources.
#
# Usage:
#   tools/test.sh                    # run all unit suites and trace fixtures
#   tools/test.sh --replay file.csv  # replay a captured (ms,ax,ay,az) CSV trace
set -euo pipefail

here="$(cd "$(dirname "$0")" && pwd)"
root="$here/.."
mkdir -p "$root/build"

bin="$root/build/host_tests"

clang++ -std=c++17 -Wall -Wextra -Werror -O2 \
  -I"$root/Clockulator" \
  "$root/Clockulator/gesture_engine.cpp" \
  "$root/Clockulator/dial.cpp" \
  "$root/tests/test_gestures.cpp" \
  -o "$bin"

if [[ $# -gt 0 ]]; then
  exec "$bin" "$@"
fi

shopt -s nullglob
traces=("$root/tests/traces/"*.csv)
exec "$bin" "${traces[@]}"
