#include "net.h"

#include <Preferences.h>
#include <WiFi.h>
#include <esp_mac.h>
#include <esp_random.h>
#include <esp_sntp.h>
#include <esp_timer.h>
#include <esp_wifi.h>
#include <freertos/FreeRTOS.h>
#include <freertos/portmacro.h>
#include <time.h>

// Exactly one mode, supplied by tools/flash.sh. Refusing to build otherwise
// means a build can never fall silently into the wrong network behaviour.
#if defined(CLOCKULATOR_MODE_HOME) == defined(CLOCKULATOR_MODE_COMPANY)
#error "Build with exactly one of CLOCKULATOR_MODE_HOME or CLOCKULATOR_MODE_COMPANY: use tools/flash.sh home|company"
#endif

static const char *NTP_SERVER = "pool.ntp.org";

void netMacAddress(char out[18]) {
  uint8_t mac[6] = { 0 };
  esp_read_mac(mac, ESP_MAC_WIFI_STA);
  snprintf(out, 18, "%02X:%02X:%02X:%02X:%02X:%02X",
           mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
}

// ---------------------------------------------------------------------------
// Shared: starting SNTP, handing sync timestamps to loop(), and logging drift
// ---------------------------------------------------------------------------

static portMUX_TYPE syncMux = portMUX_INITIALIZER_UNLOCKED;
static bool syncPending = false;
static int64_t pendingSyncTimerUs = 0;
static int64_t pendingSyncEpochUs = 0;

static int64_t lastSyncTimerUs = 0;
static int64_t lastSyncEpochUs = 0;

// Drift only rises above network jitter (milliseconds) over long spans. Across
// the home build's one-minute interval it is noise, so it is not reported.
static const int64_t DRIFT_MIN_SPAN_US = 10LL * 60 * 1000000;

// Runs on LwIP's tcpip_thread: capture the crystal timestamp immediately and
// hand off to loop() so formatting and Serial writes stay on one task.
static void onTimeSync(struct timeval *tv) {
  int64_t timerUs = esp_timer_get_time();
  int64_t epochUs = (int64_t)tv->tv_sec * 1000000LL + tv->tv_usec;

  portENTER_CRITICAL(&syncMux);
  pendingSyncTimerUs = timerUs;
  pendingSyncEpochUs = epochUs;
  syncPending = true;
  portEXIT_CRITICAL(&syncMux);
}

static bool consumeTimeSync() {
  int64_t timerUs = 0;
  int64_t epochUs = 0;
  bool got = false;

  portENTER_CRITICAL(&syncMux);
  if (syncPending) {
    timerUs = pendingSyncTimerUs;
    epochUs = pendingSyncEpochUs;
    syncPending = false;
    got = true;
  }
  portEXIT_CRITICAL(&syncMux);
  if (!got) return false;

  struct tm utc;
  time_t t = (time_t)(epochUs / 1000000LL);
  gmtime_r(&t, &utc);
  char stamp[32];
  strftime(stamp, sizeof stamp, "%Y-%m-%d %H:%M:%S", &utc);

  int64_t spanUs = timerUs - lastSyncTimerUs;
  if (lastSyncTimerUs && spanUs >= DRIFT_MIN_SPAN_US) {
    // esp_timer counts the crystal and SNTP never adjusts it, so the gap between
    // how far NTP time moved and how far the crystal counted is the crystal's
    // drift since the last sync. Positive means the crystal ran slow.
    double driftS = ((epochUs - lastSyncEpochUs) - spanUs) / 1e6;
    Serial.printf("ntp: synced %s UTC, drift %+.3f s over %.2f h (%+.1f ppm)\n",
                  stamp, driftS, spanUs / 3.6e9, driftS / (spanUs / 1e6) * 1e6);
  } else {
    Serial.printf("ntp: synced %s UTC\n", stamp);
  }

  lastSyncTimerUs = timerUs;
  lastSyncEpochUs = epochUs;
  return true;
}

// configTzTime() resets TZ as a side effect, so it is always given the zone that
// is currently selected rather than a fixed one.
static void startSntp(const char *posixTz) {
  portENTER_CRITICAL(&syncMux);
  syncPending = false;
  portEXIT_CRITICAL(&syncMux);
  sntp_set_time_sync_notification_cb(onTimeSync);
  configTzTime(posixTz, NTP_SERVER);
}

#if defined(CLOCKULATOR_MODE_HOME)
// ---------------------------------------------------------------------------
// Home: WiFiManager captive portal, always connected, NTP every minute
// ---------------------------------------------------------------------------

#include <WiFiManager.h>
#include "display.h"
#include "gestures.h"

// Credentials come from WiFiManager's captive portal and live in NVS. The portal
// opens by itself when nothing is saved. To re-run it deliberately, hold the
// device face-down: this hardware has no button, so the accelerometer stands in
// for one. Inverted reads az/|a| about -1.00 against +0.92 upright, so it cannot
// trigger by accident, and the prism has to come off to do it at all.
//
// The portal is an open access point that accepts firmware uploads without
// authentication -- WiFiManager registers /update and /u unconditionally. That
// is acceptable at home, and it is why the company build leaves WiFiManager out.
static const char *AP_NAME = "Clockulator";
static const uint32_t PORTAL_TIMEOUT_S        = 180;
static const uint32_t FACE_DOWN_HOLD_MS       = 3000;
static const uint32_t WIFI_RETRY_MS           = 30000;
static const uint32_t WIFI_DISCONNECT_WAIT_MS = 1000;
static const uint32_t SYNC_INTERVAL_MS        = 60UL * 1000;   // the original resynced every 60s

static uint32_t lastWifiAttemptMs = 0;
static bool wifiWasConnected = false;
static bool wifiDisconnecting = false;
static uint32_t disconnectStartMs = 0;

// Shown while the portal is up, so the screen is not just a blank clock.
static void onPortalStart(WiFiManager *wm) {
  (void)wm;
  Serial.printf("wifi: config portal up, join '%s' then browse to %s\n",
                AP_NAME, WiFi.softAPIP().toString().c_str());
  displayMessage("SETUP", "join wifi network", AP_NAME);
}

// Modal: blocks until provisioned or timed out, then returns to being a clock.
// GestureEngine detects the polling gap on the next sample and latches
// face-down automatically, so no explicit gesture reset is needed here.
static void enterConfigPortal() {
  Serial.println("wifi: entering config portal on request");
  WiFiManager wm;
  wm.setAPCallback(onPortalStart);
  wm.setConfigPortalTimeout(PORTAL_TIMEOUT_S);
  bool ok = wm.startConfigPortal(AP_NAME);
  Serial.printf("wifi: portal closed, %s\n", ok ? "connected" : "not connected");

  lastWifiAttemptMs = millis();
  wifiWasConnected = (WiFi.status() == WL_CONNECTED);
  wifiDisconnecting = false;
}

static void startWifi() {
  lastWifiAttemptMs = millis();
  WiFi.mode(WIFI_STA);
  WiFi.begin();   // reuse whatever the portal saved
  Serial.printf("wifi: [%lu ms] reconnecting with saved credentials\n", (unsigned long)millis());
}

void netBegin(const char *posixTz) {
  // Face-down at boot forces the portal too (measured during gesturesBegin()).
  bool forcePortal = screenFacingDown();
  if (forcePortal) Serial.println("wifi: booted face-down, forcing config portal");

  WiFiManager wm;
  wm.setAPCallback(onPortalStart);
  // Bounded, so a device that is never provisioned still boots and runs as a
  // clock rather than sitting in the portal for ever.
  wm.setConfigPortalTimeout(PORTAL_TIMEOUT_S);
  wm.setConnectTimeout(20);

  bool connected = forcePortal ? wm.startConfigPortal(AP_NAME) : wm.autoConnect(AP_NAME);
  Serial.printf("wifi: [%lu ms] %s\n", (unsigned long)millis(),
                connected ? "connected" : "no connection, continuing anyway");

  // Seed both, or netPoll() sees a stale zero timer and an unset flag and tears
  // down the connection that was just established.
  lastWifiAttemptMs = millis();
  wifiWasConnected = (WiFi.status() == WL_CONNECTED);
  wifiDisconnecting = false;

  sntp_set_sync_interval(SYNC_INTERVAL_MS);
  startSntp(posixTz);
}

void netPoll(const char *posixTz) {
  (void)posixTz;   // SNTP keeps running here, so TZ is never reset after boot
  (void)consumeTimeSync();
  uint32_t nowMs = millis();

  if (faceDownHeldMs() > FACE_DOWN_HOLD_MS) {
    enterConfigPortal();
    return;
  }

  bool isConnected = (WiFi.status() == WL_CONNECTED);
  if (isConnected != wifiWasConnected) {
    wifiWasConnected = isConnected;
    if (isConnected) {
      wifiDisconnecting = false;
      Serial.printf("wifi: [%lu ms] connected, ip %s\n", (unsigned long)nowMs, WiFi.localIP().toString().c_str());
    } else {
      // Give the ESP32 stack's own auto-reconnect a full retry window before
      // forcing a disconnect/begin cycle.
      lastWifiAttemptMs = nowMs;
      Serial.printf("wifi: [%lu ms] connection lost (status=%d)\n", (unsigned long)nowMs, (int)WiFi.status());
    }
  }
  if (!isConnected) {
    if (wifiDisconnecting) {
      if (nowMs - disconnectStartMs >= WIFI_DISCONNECT_WAIT_MS) {
        wifiDisconnecting = false;
        startWifi();
      }
    } else if (nowMs - lastWifiAttemptMs > WIFI_RETRY_MS) {
      Serial.println("wifi: retrying");
      // Initiate async disconnect and let WIFI_DISCONNECT_WAIT_MS elapse across
      // loop() passes before WiFi.begin(), so STA.connect() never sees a stale
      // connected bit (e.g. after LOST_IP) and gestures never stall.
      WiFi.disconnect(false, false);
      wifiDisconnecting = true;
      disconnectStartMs = nowMs;
    }
  }
}

#else
// ---------------------------------------------------------------------------
// Company: fixed guest-network credentials, no portal, radio on only to sync
// ---------------------------------------------------------------------------

#if __has_include("wifi_config.h")
#include "wifi_config.h"
#else
#error "The company build needs wifi_config.h: copy wifi_config.h.example to wifi_config.h and fill it in"
#endif

// The clock needs the network for a few seconds a day. Between syncs the radio
// is off, so the device is invisible on the network: nothing to spoof, ping or
// deauth. The crystal carries the time in between; each sync logs the drift.
//
// Built to run as a fleet. A fixed 24h interval would anchor every device's
// sync to its boot time, so a building-wide power cut would line a thousand of
// them up to join the network, and hit NTP from behind one NAT address, in the
// same second every day for ever. Instead each device syncs once a day at its
// own UTC time of day, derived from its MAC and anchored to the wall clock, so
// a mass reboot cannot correlate them. Boot syncs and retries are spread too,
// except on a device that has never synced (see hasSynced).
static const uint32_t DAY_S              = 86400;
static const uint32_t MIN_SYNC_GAP_S     = 3600;      // skip a slot this close after a sync
static const uint32_t BOOT_DELAY_MAX_S   = 120;       // spreads a mass reboot's first syncs
static const uint32_t CONNECT_TIMEOUT_MS = 30000;
static const uint32_t SYNC_TIMEOUT_MS    = 60000;
static const uint32_t RETRY_MIN_MS       = 60UL * 1000;
static const uint32_t RETRY_MAX_MS       = 15UL * 60 * 1000;

enum SyncPhase { PHASE_IDLE, PHASE_CONNECTING, PHASE_SYNCING };
static SyncPhase phase = PHASE_IDLE;
static uint32_t phaseStartMs = 0;
static uint32_t idleForMs = 0;
static uint32_t retryMs = RETRY_MIN_MS;

static uint32_t dailySlotS = 0;   // this device's sync time, UTC seconds past midnight
static uint32_t rngState = 1;     // retry jitter

// Whether this device has ever completed a sync, kept in NVS so it survives both
// reboots and reflashing. Devices are handed out one at a time, so until the
// first sync there is no fleet to collide with and nothing to gain by making a
// new user wait out the boot delay. Set on a sync rather than on joining the
// network, since only a sync proves the whole path.
static const char *PREFS_NS  = "net";
static const char *SYNCED_KEY = "synced";
static bool hasSynced = false;

static void loadHasSynced() {
  Preferences prefs;
  if (!prefs.begin(PREFS_NS, true)) return;   // absent until the first sync
  hasSynced = prefs.getBool(SYNCED_KEY, false);
  prefs.end();
}

// Written once per device, not once per sync.
static void recordSynced() {
  if (hasSynced) return;
  Preferences prefs;
  bool ok = prefs.begin(PREFS_NS, false) && prefs.putBool(SYNCED_KEY, true) == 1;
  prefs.end();
  hasSynced = ok;
  if (ok) Serial.println("wifi: first successful sync recorded, boot delay applies from the next boot");
  else    Serial.println("wifi: WARNING could not record first sync, next boot will not delay");
}

// FNV-1a, then MurmurHash3's finaliser. The finaliser matters: MACs from one
// production batch are sequential, and without a strong final mix they cluster.
// Modelled offline for 1,000 sequential MACs: raw MAC mod 86400 put 844 devices
// in one 15-minute window; this hash puts at most 19 there, the same as random.
static uint32_t fmix32(uint32_t h) {
  h ^= h >> 16; h *= 0x85ebca6bu;
  h ^= h >> 13; h *= 0xc2b2ae35u;
  h ^= h >> 16;
  return h;
}

static uint32_t deviceHash() {
  uint8_t mac[6];
  esp_read_mac(mac, ESP_MAC_WIFI_STA);
  uint32_t h = 2166136261u;
  for (uint8_t b : mac) { h ^= b; h *= 16777619u; }
  return fmix32(h);
}

// xorshift32, for retry jitter only. Scheduling uses the MAC rather than a
// random number, because a fleet of identical boards on identical firmware that
// all drew the same "random" slot would be no spread at all.
static uint32_t nextRand() {
  rngState ^= rngState << 13;
  rngState ^= rngState >> 17;
  rngState ^= rngState << 5;
  return rngState;
}

static void radioOff() {
  if (esp_sntp_enabled()) esp_sntp_stop();
  WiFi.disconnect(true);
  WiFi.mode(WIFI_OFF);
}

static void goIdle(uint32_t forMs) {
  phase = PHASE_IDLE;
  phaseStartMs = millis();
  idleForMs = forMs;
}

// Exponential backoff with full jitter: wait a random time up to the current
// backoff, so devices that fail together (the AP or NTP going down) do not
// retry together.
static void syncFailed(const char *why) {
  radioOff();
  uint32_t waitMs = 5000 + nextRand() % retryMs;
  Serial.printf("wifi: sync failed (%s), radio off, retrying in %lu s\n", why, (unsigned long)(waitMs / 1000));
  goIdle(waitMs);
  retryMs = (retryMs * 2 > RETRY_MAX_MS) ? RETRY_MAX_MS : retryMs * 2;
}

// Next occurrence of this device's slot, measured from a clock that has just
// been synced, so it is accurate.
static void scheduleDailySync() {
  time_t now = time(nullptr);
  uint32_t todS = (uint32_t)(now % DAY_S);
  uint32_t waitS = (dailySlotS + DAY_S - todS) % DAY_S;
  if (waitS < MIN_SYNC_GAP_S) waitS += DAY_S;   // at most 25h between syncs

  time_t at = now + waitS;
  struct tm t;
  gmtime_r(&at, &t);
  Serial.printf("wifi: radio off, next sync %02d:%02d:%02d UTC (in %.1f h)\n",
                t.tm_hour, t.tm_min, t.tm_sec, waitS / 3600.0);
  goIdle(waitS * 1000UL);
}

void netBegin(const char *posixTz) {
  (void)posixTz;   // SNTP is started per sync, in netPoll()

  // A home build keeps its network's password in NVS, via WiFiManager. This
  // build never uses stored credentials, and a device carried into the office
  // should not be holding the home password in flash, so scrub it. This must
  // happen while storage is still flash; after the switch to RAM below, an
  // erase would only clear RAM.
  //
  // Clear only the STA credentials, by writing a blank STA config. Two more
  // obvious routes both fail here, found on the hardware:
  //  - esp_wifi_restore() resets the whole WiFi stack, mode included, underneath
  //    the Arduino layer's cached state, and the first connect after it failed.
  //    That would have hit exactly the first boot of a device newly moved from
  //    home to the office.
  //  - WiFi.disconnect(false, true) refuses to erase until the station's
  //    "started" event has arrived, which is just after WiFi.mode() returns, so
  //    straight after a bare WiFi.mode() it silently erases nothing.
  // Setting the config directly has neither problem, and leaves the mode alone.
  //
  // Wait for STA_START before tearing WiFi back down below: bare
  // WiFi.mode(WIFI_STA) returns before sys_evt runs wifi_start(), so an
  // immediate WiFi.mode(WIFI_OFF) races with esp_wifi_internal_reg_rxcb()
  // ("netstack cb reg failed with 12308", ESP_ERR_WIFI_STOP_STATE) and with
  // STAClass::onDisable() deleting the interface event group.
  WiFi.STA.begin(false);
  wifi_config_t stored;
  if (esp_wifi_get_config(WIFI_IF_STA, &stored) == ESP_OK && stored.sta.ssid[0]) {
    Serial.printf("wifi: erasing stored credentials for '%.32s'\n", (char *)stored.sta.ssid);
    wifi_config_t blank;
    memset(&blank, 0, sizeof blank);
    esp_err_t err = esp_wifi_set_config(WIFI_IF_STA, &blank);
    if (err != ESP_OK) {
      Serial.printf("wifi: WARNING erase failed (%s), credentials may remain in flash\n", esp_err_to_name(err));
    }
  } else {
    Serial.println("wifi: no stored credentials");
  }

  // From here on, credentials live in RAM only, so the daily begin() does not
  // write the guest password to flash every time.
  WiFi.persistent(false);
  esp_wifi_set_storage(WIFI_STORAGE_RAM);

  // Draw entropy while the radio is still on: without RF the ESP32's generator
  // is only pseudo-random. Mixed with the MAC hash so it differs per device
  // regardless.
  uint32_t h = deviceHash();
  rngState = h ^ esp_random();
  if (!rngState) rngState = 1;
  WiFi.mode(WIFI_OFF);

  dailySlotS = fmix32(h ^ 0x9e3779b9u) % DAY_S;
  uint32_t bootDelayS = fmix32(h ^ 0x7f4a7c15u) % BOOT_DELAY_MAX_S;
  Serial.printf("wifi: device slot %02lu:%02lu:%02lu UTC daily, boot delay %lu s\n",
                (unsigned long)(dailySlotS / 3600), (unsigned long)(dailySlotS / 60 % 60),
                (unsigned long)(dailySlotS % 60), (unsigned long)bootDelayS);

  loadHasSynced();
  if (!hasSynced) {
    Serial.println("wifi: never synced, skipping the boot delay");
    bootDelayS = 0;
  }
  goIdle(bootDelayS * 1000UL);
}

void netPoll(const char *posixTz) {
  uint32_t now = millis();

  switch (phase) {
    case PHASE_IDLE:
      if (now - phaseStartMs >= idleForMs) {
        Serial.printf("wifi: radio on, joining '%s'\n", WIFI_SSID);
        WiFi.mode(WIFI_STA);
        WiFi.begin(WIFI_SSID, WIFI_PASS);
        phase = PHASE_CONNECTING;
        phaseStartMs = now;
      }
      break;

    case PHASE_CONNECTING:
      if (WiFi.isConnected()) {
        Serial.printf("wifi: connected, ip %s\n", WiFi.localIP().toString().c_str());
        startSntp(posixTz);
        phase = PHASE_SYNCING;
        phaseStartMs = now;
      } else if (now - phaseStartMs > CONNECT_TIMEOUT_MS) {
        syncFailed("could not join network");
      }
      break;

    case PHASE_SYNCING:
      if (consumeTimeSync()) {
        radioOff();
        recordSynced();
        retryMs = RETRY_MIN_MS;
        scheduleDailySync();
      } else if (now - phaseStartMs > SYNC_TIMEOUT_MS) {
        syncFailed("no NTP response");
      }
      break;
  }
}

#endif
