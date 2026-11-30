#!/usr/bin/env bash
# Run host tests, compile both Clockulator modes without uploading, and verify
# the binary invariants required by AGENTS.md:
#   1. Host GestureEngine + DialController unit and CSV trace suites pass
#   2. Both home and company modes compile with zero warnings in Clockulator/
#   3. Both ELFs link PSRAM init (__esp_system_init_fn_init_psram / psramInit)
#   4. The company binary contains no WiFiManager or /wifisave strings
set -euo pipefail

here="$(cd "$(dirname "$0")" && pwd)"
root="$(cd "$here/.." && pwd)"
sketch="$root/Clockulator"
tft_setup="$sketch/tft_setup.h"

git_sha="$(git -C "$root" rev-parse --short=6 HEAD 2>/dev/null || echo unknown)"
commit_flags="-DCLOCKULATOR_COMMIT=$git_sha"
if [[ -n "$(git -C "$root" status --porcelain --untracked-files=no 2>/dev/null || true)" ]]; then
  commit_flags="$commit_flags -DCLOCKULATOR_DIRTY=1"
fi

echo "==> Running host unit and trace tests"
"$here/test.sh"

cli="$(command -v arduino-cli || true)"
if [[ -z "$cli" ]]; then
  bundled="/Applications/Arduino IDE.app/Contents/Resources/app/lib/backend/resources/arduino-cli"
  [[ -x "$bundled" ]] && cli="$bundled"
fi
if [[ -z "$cli" ]]; then
  echo "arduino-cli not found: install it, or install Arduino IDE 2.x" >&2
  exit 1
fi

tmp_dir="$(mktemp -d)"
cleanup() {
  [[ -n "$tmp_dir" && -d "$tmp_dir" ]] && rm -rf "$tmp_dir"
}
trap cleanup EXIT

extra_company_inc=""
if [[ ! -f "$sketch/wifi_config.h" ]]; then
  cp "$sketch/wifi_config.h.example" "$tmp_dir/wifi_config.h"
  extra_company_inc=" -I\"$tmp_dir\""
  echo "note: Clockulator/wifi_config.h absent; compiling company mode against wifi_config.h.example"
fi

compile_mode() {
  local mode="$1"
  local define="$2"
  local inc_flag="${3:-}"
  local build_dir="$sketch/build/$mode"
  local log_file="$tmp_dir/$mode-compile.log"

  mkdir -p "$build_dir"
  echo "==> Compiling $mode mode (commit $git_sha)"
  "$cli" compile \
    --warnings default \
    --build-path "$build_dir" \
    --build-property "compiler.cpp.extra_flags=$define $commit_flags -include \"$tft_setup\"$inc_flag -Wall -Wextra" \
    "$sketch" >"$log_file" 2>&1 || {
      cat "$log_file" >&2
      exit 1
    }

  if grep -E "^$sketch/.*: warning:" "$log_file" >&2; then
    echo "FAIL: compiler warnings in Clockulator/ ($mode mode)" >&2
    exit 1
  fi

  local elf="$build_dir/Clockulator.ino.elf"
  local map="$build_dir/Clockulator.ino.map"
  if ! grep -aq "psramInit" "$elf" || ! grep -q "__esp_system_init_fn_init_psram" "$map"; then
    echo "FAIL: PSRAM initialisation missing from $mode build (check BOARD_HAS_PSRAM)" >&2
    exit 1
  fi

  grep -E "^(Sketch uses|Global variables use)" "$log_file" | sed "s/^/  [$mode] /"
}

compile_mode home "-DCLOCKULATOR_MODE_HOME"
compile_mode company "-DCLOCKULATOR_MODE_COMPANY" "$extra_company_inc"

company_bin="$sketch/build/company/Clockulator.ino.bin"
home_bin="$sketch/build/home/Clockulator.ino.bin"

if strings "$company_bin" | grep -Eq '/wifisave|WiFiManager'; then
  echo "FAIL: WiFiManager symbols/routes found in company binary!" >&2
  exit 1
fi

home_bytes="$(wc -c <"$home_bin" | tr -d ' ')"
company_bytes="$(wc -c <"$company_bin" | tr -d ' ')"
echo "==> Verified invariants: PSRAM linked, no WiFiManager in company.bin"
echo "    home.bin:    $home_bytes bytes"
echo "    company.bin: $company_bytes bytes"
