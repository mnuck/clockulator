/*
 * Clockulator, ported to the Waveshare ESP32-S3-LCD-1.3.
 *
 * Original: ESP8266 + two TM1637 4-digit displays + rotary encoder + button.
 * https://github.com/mnuck/clockulator
 *
 * Theory of Operation:
 *    Synchronises to pool.ntp.org and shows UTC on the top half of the panel
 *    and local time on the bottom. Tilting the device offsets both clocks to
 *    show time in the past or future; tapping it on the desk returns to the
 *    present, as does leaving it alone for ten seconds.
 *
 *    Tilt works like a kitchen timer's H and M buttons. A shallow tilt (~30
 *    degrees) steps minutes, a deep tilt (~60 degrees) steps hours, and the
 *    direction of tilt decides forward or back. Holding a tilt keeps stepping,
 *    accelerating the longer it is held.
 *
 * But Why?
 *    Four common questions:
 *    1. What time is it right now?
 *    2. What time is it UTC right now?
 *    3. When it is timeX here, what time is it UTC?
 *    4. When it is timeX UTC, what time is it here?
 *
 * Hardware:
 *    ESP32-S3, 240x240 ST7789 panel, QMI8658 6-axis IMU.
 *    The rotary encoder and button are replaced by tilt and tap gestures on
 *    the accelerometer. See gestures.cpp for the measured thresholds and
 *    dial.cpp for the gear stepper.
 *
 * Build modes:
 *    Home and company builds differ only in networking; see net.h. Build with
 *    tools/flash.sh home|company, which refuses to build without a mode.
 */

#include <Arduino.h>
#include <time.h>

#include <Preferences.h>

#include "dial.h"
#include "display.h"
#include "gestures.h"
#include "net.h"
#include "zones.h"

// The local zone is chosen by tapping the device's left/right edge on the desk;
// see zones.h. POSIX rules replace the original's NTPClient + Timezone
// libraries and hand-written TimeChangeRules; %Z yields the DST label on its own.

static Preferences prefs;
static int zoneIndex = 0;
static DialController dial;

// Anything past 2020 means SNTP has landed at least once.
static const time_t CLOCK_VALID_AFTER = 1600000000;

static void applyZone(int idx, bool persist) {
  if (idx < 0) idx = ZONE_COUNT - 1;
  if (idx >= ZONE_COUNT) idx = 0;
  zoneIndex = idx;

  setenv("TZ", ZONES[zoneIndex].posix, 1);
  tzset();

  if (persist) prefs.putInt("zone", zoneIndex);
  Serial.printf("zone: %s (%s)\n", ZONES[zoneIndex].name, ZONES[zoneIndex].posix);
  displayForceRedraw();
}

void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println("\nClockulator");

  displayBegin();
  displayClocks(-1, -1, -1, -1, "", 0);

  dial.setLogger([](const char *line) { Serial.println(line); });
  if (!gesturesBegin()) {
    // No IMU means no gestures, but it is still a clock. Do not hang.
    Serial.println("gestures: QMI8658 not found - clock only, no gestures");
  }

  prefs.begin("clockulator", false);
  zoneIndex = prefs.getInt("zone", 0);
  if (zoneIndex < 0 || zoneIndex >= ZONE_COUNT) zoneIndex = 0;
  applyZone(zoneIndex, false);

  netBegin(ZONES[zoneIndex].posix);
}

void loop() {
  gesturesPoll();
  netPoll(ZONES[zoneIndex].posix);

  DialStepResult step = dial.update(millis(), takeTap(), tiltDeg(), tiltVoided());
  if (step.zoneDelta != 0) {
    applyZone(zoneIndex + step.zoneDelta, true);
  }

  time_t base = time(nullptr);
  if (base < CLOCK_VALID_AFTER) {
    displayClocks(-1, -1, -1, -1, "", millis() / 1000);
    return;
  }

  time_t moment = base + dial.offsetSeconds();
  struct tm utc, loc;
  gmtime_r(&moment, &utc);
  localtime_r(&moment, &loc);

  // Shimmer follows the real time of day, not the dialled-up time, so scrolling
  // the clock does not drag the colour around with it.
  struct tm realLoc;
  localtime_r(&base, &realLoc);
  uint32_t phaseSeconds = realLoc.tm_hour * 3600u + realLoc.tm_min * 60u + realLoc.tm_sec;

  char abbrev[8];
  strftime(abbrev, sizeof abbrev, "%Z", &loc);

  char label[32];
  snprintf(label, sizeof label, "%s %s", ZONES[zoneIndex].name, abbrev);

  displayClocks(utc.tm_hour, utc.tm_min, loc.tm_hour, loc.tm_min, label, phaseSeconds);
}
