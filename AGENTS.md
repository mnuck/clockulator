# AGENTS.md

Guidance for coding agents working in this repository. `README.md` describes
what the device does; this file covers what is not obvious from the code.

## Layout

- `ClockSpin/` is the original ESP8266 build (two TM1637 displays, rotary
  encoder). It is legacy and uses a different board and library set. The
  board settings and tools below do not apply to it.
- `Clockulator/` is the ESP32-S3 build for a Waveshare ESP32-S3-LCD-1.3 viewed
  through a prism. Networking lives in `net.cpp`, sensing in `gestures.cpp` and
  `gesture_engine.cpp`, gear stepping in `dial.cpp`, rendering in `display.cpp`
  (with TFT_eSPI pin/driver setup in `tft_setup.h`), and timezones in `zones.h`.
- `tools/` holds `flash.sh` (build and upload), `check.sh` (run host tests,
  compile both modes, and verify binary invariants), `test.sh` (host unit and
  CSV trace tests), and `cap.py` (capture serial output, resetting by default).

An Arduino sketch's folder name must match its `.ino`, so do not rename either
directory without renaming the sketch.

## Building

    tools/check.sh
    tools/flash.sh home|company [port]
    tools/cap.py [--no-reset] [seconds] [port]
    tools/test.sh [--replay trace.csv]

- Board settings live in `Clockulator/sketch.yaml`. Do not hand-edit the FQBN
  string; regenerate it with `arduino-cli board attach`.
- The build **requires** exactly one of `CLOCKULATOR_MODE_HOME` or
  `CLOCKULATOR_MODE_COMPANY`, and `net.cpp` has an `#error` without one. A plain
  Arduino IDE build fails on purpose.
- `flash.sh` passes the mode through the `compiler.cpp.extra_flags` property.
  Never override `build.defines` or `build.extra_flags` instead. The PSRAM board
  option puts `-DBOARD_HAS_PSRAM` in `build.defines`, and the ESP32 platform uses
  `build.extra_flags` for `-DESP32` and the core debug level. Overriding either
  breaks the build in quiet ways: losing `BOARD_HAS_PSRAM` is hidden while
  arduino-cli reuses a cached core that was built with it.
- The company build needs `Clockulator/wifi_config.h`, copied from
  `wifi_config.h.example`.
- `PartitionScheme=huge_app` is load-bearing. The firmware is about 1.1 MB, and
  the default scheme's app slot is about 1.3 MB.
- After any change, compile **both** modes. If a change should touch only one
  mode, check that the other mode's binary size is unchanged.

## Hardware and library traps

These were each found on the hardware; the code carries the details.

- **TFT_eSPI needs one local fix in the library.** Pinout, `USE_FSPI_PORT`
  (without which `tft.begin()` crashes with StoreProhibited), and
  `TFT_MISO -1` live in `Clockulator/tft_setup.h`, injected via `-include` by
  `flash.sh` and `check.sh`. In the library's
  `Processors/TFT_eSPI_ESP32_S3.h`, still drop `CONFIG_IDF_TARGET_ESP32S3`
  from the block that aliases `TFT_MISO` onto `TFT_MOSI` (without which SPI
  hangs on the busy flag); `display.cpp` checks `TFT_MISO == -1` after
  `<TFT_eSPI.h>` so an unpatched library fails to compile rather than hanging
  at boot.
- **The QMI8658 does not honour its configured accelerometer range.** Asking for
  8G has been observed reading half scale. Every threshold is therefore a
  multiple of *measured* resting gravity. Never introduce an absolute-g
  threshold.
- **The IMU often fails to answer on a cold boot.** `gesturesBegin()` retries
  and re-initialises the I2C bus between attempts; keep that.
- **Axes are not the obvious ones.** Tilt is read about X (`atan2(ax, az)`).
  Taps are classified by impulse direction: an edge struck on the desk is X
  (the sign gives the side), a flat tap is Z.
- **The panel is viewed through a prism**, hence `setRotation(4)`, the vendor's
  mirrored mode. `PRISM` in `display.cpp` switches it.
- **`configTime()` and `configTzTime()` reset `TZ`.** Always pass the currently
  selected zone when starting SNTP.
- **WiFi credential storage is decided at WiFi init.** `WiFi.persistent(false)`
  called later does not stop `WiFi.begin(ssid, pass)` writing to flash.
- **Erasing stored credentials:** write a blank STA config with
  `esp_wifi_set_config`. `esp_wifi_restore()` resets the WiFi mode under the
  Arduino layer and breaks the next connect, and
  `WiFi.disconnect(false, true)` silently skips the erase if called before
  the station's start event arrives.
- The sensor constants in `gestures.cpp` came from calibration captures on the
  device. Retune them from measurement, not from datasheets.

## Rules

- **The repository is public.** Never commit `wifi_config.h`, real SSIDs,
  passwords, or inventories of deployed devices. Do not print the contents of
  `wifi_config.h`; check it by pattern instead. Redact the SSID from any serial
  log you show.
- **Do not change the company-mode slot derivation** (the FNV-1a and fmix32
  hash, its salt constants, `DAY_S`, or `BOOT_DELAY_MAX_S`) without saying so
  explicitly. It silently moves the daily sync time and boot delay of every
  deployed device, and invalidates any record of devices by slot. The MAC is
  hashed rather than used raw because sequential MACs from one batch would
  otherwise cluster in a single window.
- **The boot delay applies only after a device's first successful sync**, recorded
  in NVS (namespace `net`, key `synced`). Reflashing does not clear it, so testing
  first-use behaviour again needs the NVS partition (0x9000, 0x5000) erased, which
  also resets the saved timezone.
- **The company build must not include WiFiManager.** Its portal accepts
  firmware uploads and erases settings without authentication. Verify with
  `strings` on the built `.bin`: `/wifisave` and `WiFiManager` must not appear.
- Keep the build-mode differences inside `net.cpp`. Do not scatter
  `#ifdef CLOCKULATOR_MODE_*` through other files.

## Verifying changes

- Prefer measuring on the hardware to reasoning about it. `cap.py` output is the
  source of truth. Log lines use the prefixes `wifi:`, `ntp:`, `zone:`, `tap:`,
  and `tilt:`.
- `cap.py` **resets the board by default**; pass `--no-reset` (`-n`) to attach
  passively when observing a scheduled event such as a daily sync. Close the
  Arduino IDE's Serial Monitor first, since it holds the port exclusively.
- When a device logs something it cannot distinguish (for example, "could not
  join network" out of range versus bad credentials), say so rather than
  guessing.
- Check a negative result against a positive control. A device that does not
  answer ping only means something if it does answer while known to be up.

## Commits

- Work on a branch and fast-forward `main`. Do not push without being asked.
- Commit messages explain *why*, including what was tried and failed on the
  hardware, since that is the history most worth keeping.
- End commit messages with co-author line that indicates your lineage. For
  example if you are Claude, use something similar to:

      Co-Authored-By: Claude Opus 5 <noreply@anthropic.com>
