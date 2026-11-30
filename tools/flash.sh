#!/usr/bin/env bash
# Build and upload Clockulator to the ESP32-S3-LCD-1.3.
#
# Board settings live in Clockulator/sketch.yaml, so arduino-cli picks them up
# on its own. This script chooses the build mode, injects Clockulator/tft_setup.h,
# and locates arduino-cli and the serial port.
#
# Usage: tools/flash.sh home|company [port]     (or set CLOCKULATOR_PORT)
#
#   home     WiFiManager setup portal, always connected
#   company  credentials from Clockulator/wifi_config.h, no portal, radio on
#            only for a daily time sync
set -euo pipefail

case "${1:-}" in
  home)    define="-DCLOCKULATOR_MODE_HOME" ;;
  company) define="-DCLOCKULATOR_MODE_COMPANY" ;;
  *)
    echo "usage: tools/flash.sh home|company [port]" >&2
    exit 2
    ;;
esac
mode="$1"

here="$(cd "$(dirname "$0")" && pwd)"
root="$(cd "$here/.." && pwd)"
sketch="$root/Clockulator"
tft_setup="$sketch/tft_setup.h"

git_sha="$(git -C "$root" rev-parse --short=6 HEAD 2>/dev/null || echo unknown)"
commit_flags="-DCLOCKULATOR_COMMIT=$git_sha"
if [[ -n "$(git -C "$root" status --porcelain --untracked-files=no 2>/dev/null || true)" ]]; then
  commit_flags="$commit_flags -DCLOCKULATOR_DIRTY=1"
fi

cli="$(command -v arduino-cli || true)"
if [[ -z "$cli" ]]; then
  # Arduino IDE 2.x bundles a copy that is not put on PATH.
  bundled="/Applications/Arduino IDE.app/Contents/Resources/app/lib/backend/resources/arduino-cli"
  [[ -x "$bundled" ]] && cli="$bundled"
fi
if [[ -z "$cli" ]]; then
  echo "arduino-cli not found: install it, or install Arduino IDE 2.x" >&2
  exit 1
fi

port="${2:-${CLOCKULATOR_PORT:-}}"
if [[ -z "$port" ]]; then
  # The board shows up twice. The CH340 bridge (wchusbserial/usbserial/ttyUSB)
  # carries both uploads and Serial output. The S3's native USB
  # (usbmodem/ttyACM) also appears but Serial is not routed there with these
  # board settings, so prefer the bridge.
  for p in /dev/cu.wchusbserial* /dev/cu.usbserial* /dev/ttyUSB* /dev/cu.usbmodem* /dev/ttyACM*; do
    if [[ -e "$p" ]]; then port="$p"; break; fi
  done
fi
if [[ -z "$port" ]]; then
  echo "no serial port found: pass one, or set CLOCKULATOR_PORT" >&2
  exit 1
fi

echo "mode: $mode   commit: $git_sha   port: $port"
# compiler.cpp.extra_flags is the platform's hook for user flags and is empty by
# default; the mode macro, commit stamp, and TFT_eSPI setup header apply to C++
# units. Two other properties must not be overridden: build.defines, where
# PSRAM=opi puts -DBOARD_HAS_PSRAM, and build.extra_flags, which the ESP32
# platform uses for -DESP32 and the core debug level.
"$cli" compile \
  --build-path "$sketch/build/$mode" \
  --build-property "compiler.cpp.extra_flags=$define $commit_flags -include \"$tft_setup\"" \
  --upload -p "$port" "$sketch"
