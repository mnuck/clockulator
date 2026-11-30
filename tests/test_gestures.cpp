#include "dial.h"
#include "gesture_engine.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <string>
#include <vector>

namespace {

static constexpr float PI_F = 3.14159265358979323846f;

struct TimedSample {
  uint32_t ms;
  float ax, ay, az;
};

// Virtual IMU + clock harness driving GestureEngine + DialController one sample
// per tick with zero blocking callbacks.
class SimRig {
public:
  SimRig(uint32_t startMs = 1000, float scale = 0.48f)
      : nowMs_(startMs), scale_(scale) {
    activeRig_ = this;
    engine.setLogger(onLog);
    dial.setLogger(onLog);
  }

  ~SimRig() {
    if (activeRig_ == this) activeRig_ = nullptr;
  }

  // Resting board orientation on the desk (~18 deg back-slant in Y-Z, matching
  // measured hardware readings g ~ (0, +0.31, +0.95) scaled by |g|).
  void setTiltDeg(float xTiltDeg, float yPitchDeg = 18.0f) {
    float rx = xTiltDeg * PI_F / 180.0f;
    float ry = yPitchDeg * PI_F / 180.0f;
    float xz = std::cos(ry);
    curAx_ = scale_ * xz * std::sin(rx);
    curAy_ = scale_ * std::sin(ry);
    curAz_ = scale_ * xz * std::cos(rx);
  }

  void setRawRel(float rx, float ry, float rz) {
    curAx_ = scale_ * rx;
    curAy_ = scale_ * ry;
    curAz_ = scale_ * rz;
  }

  bool bootCalibrate() {
    engine.beginBootCalibration(nowMs_);
    for (uint32_t i = 0; i < GestureEngine::NEUTRAL_CAPTURE_MS; i++) {
      nowMs_ += 1;
      engine.pollSample(nowMs_, curAx_, curAy_, curAz_);
    }
    return engine.finishBootCalibration();
  }

  bool bootFacingDown() {
    return engine.screenFacingDown();
  }

  void stepSample(uint32_t dtMs, float ax, float ay, float az) {
    nowMs_ += dtMs;
    engine.pollSample(nowMs_, ax, ay, az);
    DialStepResult r = dial.update(nowMs_, engine.takeTap(),
                                   engine.tiltDeg(), engine.tiltVoided());
    zoneDeltaSum += r.zoneDelta;
    if (r.zoneDelta != 0) zoneSteps.push_back(r.zoneDelta);
  }

  // Advance simulation by durationMs at stepMs cadence (default 1 kHz).
  void runMs(uint32_t durationMs, uint32_t stepMs = 1) {
    uint32_t elapsed = 0;
    while (elapsed < durationMs) {
      uint32_t dt = (durationMs - elapsed < stepMs) ? (durationMs - elapsed) : stepMs;
      stepSample(dt, curAx_, curAy_, curAz_);
      elapsed += dt;
    }
  }

  void sweepTilt(float startDeg, float endDeg, uint32_t durationMs, float yPitchDeg = 18.0f) {
    for (uint32_t i = 1; i <= durationMs; i++) {
      float t = static_cast<float>(i) / static_cast<float>(durationMs);
      setTiltDeg(startDeg + (endDeg - startDeg) * t, yPitchDeg);
      runMs(1);
    }
  }

  // Feed an impact waveform sample-by-sample across the 60 ms peak-follow window.
  void strikeRel(float peakRx, float peakRy, float peakRz,
                 float postRx = 0.0f, float postRy = 0.31f, float postRz = 0.95f) {
    // Trigger sample exceeding 2.5 * |g|:
    float trigRx = postRx + (peakRx - postRx) * 0.6f;
    float trigRy = postRy + (peakRy - postRy) * 0.6f;
    float trigRz = postRz + (peakRz - postRz) * 0.6f;
    if (std::sqrt(trigRx*trigRx + trigRy*trigRy + trigRz*trigRz) <= 2.6f) {
      trigRx = peakRx * 0.8f;
      trigRy = peakRy * 0.8f;
      trigRz = peakRz * 0.8f;
    }
    stepSample(1, scale_ * trigRx, scale_ * trigRy, scale_ * trigRz);

    for (uint32_t k = 1; k <= 65; k++) {
      float w = (k <= 15) ? (static_cast<float>(k) / 15.0f)
              : (k <= 25) ? 1.0f
                          : 0.0f;
      float rx = postRx + (peakRx - postRx) * w;
      float ry = postRy + (peakRy - postRy) * w;
      float rz = postRz + (peakRz - postRz) * w;
      stepSample(1, scale_ * rx, scale_ * ry, scale_ * rz);
    }
    curAx_ = scale_ * postRx;
    curAy_ = scale_ * postRy;
    curAz_ = scale_ * postRz;
  }

  uint32_t nowMs() const { return nowMs_; }
  void advanceBlockedMs(uint32_t stallMs) { nowMs_ += stallMs; }

  bool sawLogContaining(const char *needle) const {
    for (const auto &s : logs) {
      if (s.find(needle) != std::string::npos) return true;
    }
    return false;
  }

  GestureEngine engine;
  DialController dial;
  std::vector<std::string> logs;
  std::vector<int> zoneSteps;
  int zoneDeltaSum = 0;

private:
  static void onLog(const char *line) {
    if (activeRig_) activeRig_->logs.emplace_back(line);
  }

  static SimRig *activeRig_;

  uint32_t nowMs_;
  float scale_;
  float curAx_ = 0.0f, curAy_ = 0.15f, curAz_ = 0.45f;
};

SimRig *SimRig::activeRig_ = nullptr;

static int failures = 0;

#define CHECK(cond)                                                            \
  do {                                                                         \
    if (!(cond)) {                                                             \
      std::fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);     \
      failures++;                                                              \
      return;                                                                  \
    }                                                                          \
  } while (0)

#define CHECK_EQ(actual, expected)                                             \
  do {                                                                         \
    auto _a = (actual);                                                        \
    auto _e = (expected);                                                      \
    if (_a != _e) {                                                            \
      std::fprintf(stderr, "FAIL %s:%d: %s == %ld, expected %ld\n",            \
                   __FILE__, __LINE__, #actual, (long)_a, (long)_e);           \
      failures++;                                                              \
      return;                                                                  \
    }                                                                          \
  } while (0)

// 1. Ratio invariance (half-scale |g| = 0.48), deadband hysteresis, and single minute step.
void test_shallow_minute_and_hysteresis() {
  SimRig rig(1000, 0.48f);
  rig.setTiltDeg(0.0f);
  CHECK(rig.bootCalibrate());
  CHECK(!rig.bootFacingDown());
  CHECK_EQ(rig.dial.offsetSeconds(), 0);

  // 16 deg handling glance stays below 20 deg entry threshold.
  rig.sweepTilt(0.0f, 16.0f, 80);
  rig.runMs(300);
  CHECK_EQ(rig.dial.offsetSeconds(), 0);

  // Deliberate ~30 deg shallow tilt enters minutes and steps +60s once.
  rig.sweepTilt(16.0f, 30.0f, 60);
  rig.runMs(100);
  CHECK_EQ(rig.dial.offsetSeconds(), 60);

  // Relaxing to 15 deg stays above 12 deg exit hysteresis.
  rig.sweepTilt(30.0f, 15.0f, 40);
  CHECK(rig.engine.tiltDeg() > 12.0f);
  rig.sweepTilt(15.0f, 22.0f, 30);
  CHECK_EQ(rig.dial.offsetSeconds(), 60);

  // Return to level exits cleanly.
  rig.sweepTilt(22.0f, 0.0f, 80);
  rig.runMs(100);
  CHECK_EQ(rig.engine.tiltDeg(), 0.0f);
  CHECK_EQ(rig.dial.offsetSeconds(), 60);
}

// 2. Regression (1fda0ae): 0 -> 60 -> 0 deep tilt moves +1h 00m, never +1h 01m or +1h 02m.
void test_deep_tilt_passthrough_and_downshift() {
  SimRig rig;
  rig.setTiltDeg(0.0f);
  CHECK(rig.bootCalibrate());

  rig.sweepTilt(0.0f, 62.0f, 120);
  rig.runMs(80);
  rig.sweepTilt(62.0f, 0.0f, 140);
  rig.runMs(100);

  CHECK_EQ(rig.dial.offsetSeconds(), 3600);

  rig.sweepTilt(0.0f, -62.0f, 120);
  rig.runMs(80);
  rig.sweepTilt(-62.0f, 0.0f, 140);
  rig.runMs(100);

  CHECK_EQ(rig.dial.offsetSeconds(), 0);
}

// 3. Regression (15da302): holding a gear accelerates smoothly from 2 Hz to 10 Hz.
void test_hold_acceleration() {
  SimRig rig;
  rig.setTiltDeg(0.0f);
  CHECK(rig.bootCalibrate());

  rig.sweepTilt(0.0f, 32.0f, 40);
  rig.runMs(3000);
  int32_t mins = rig.dial.offsetSeconds() / 60;
  CHECK(mins >= 19 && mins <= 22);
}

// 4. Regression (e7b7061): overshoot past 90 deg and wobbling near vertical does not
// machine-gun hour steps, and briefly swinging through 0 deg (<200 ms) does not rearm.
void test_past_vertical_wobble_voids_until_level() {
  SimRig rig;
  rig.setTiltDeg(0.0f);
  CHECK(rig.bootCalibrate());

  rig.sweepTilt(0.0f, 105.0f, 150);
  CHECK(rig.engine.tiltVoided());
  CHECK_EQ(rig.dial.offsetSeconds(), 3600);

  for (int i = 0; i < 20; i++) {
    rig.sweepTilt(105.0f, 75.0f, 50);
    rig.sweepTilt(75.0f, 105.0f, 50);
  }
  CHECK(rig.engine.tiltVoided());
  CHECK_EQ(rig.dial.offsetSeconds(), 3600);

  rig.setTiltDeg(0.0f);
  rig.runMs(50);
  CHECK(rig.engine.tiltVoided());
  rig.setTiltDeg(50.0f);
  rig.runMs(200);
  CHECK_EQ(rig.dial.offsetSeconds(), 3600);

  rig.setTiltDeg(0.0f);
  rig.runMs(300);
  CHECK(!rig.engine.tiltVoided());
}

// 5. Regression (e7b7061 + f1af751 + d71d561):
// Swinging from an existing offset into an edge tap across >200 ms Y-Z pitch
// undoes the swing tilt and refreshes the idle timer.
void test_edge_tap_undoes_swing_across_yz_pitch() {
  SimRig rig;
  rig.setTiltDeg(0.0f);
  CHECK(rig.bootCalibrate());

  rig.sweepTilt(0.0f, 62.0f, 100);
  rig.sweepTilt(62.0f, 0.0f, 100);
  rig.runMs(9200);
  CHECK_EQ(rig.dial.offsetSeconds(), 3600);

  rig.sweepTilt(0.0f, 65.0f, 100);
  CHECK_EQ(rig.dial.offsetSeconds(), 7200);
  rig.setRawRel(0.10f, 0.96f, 0.10f);
  rig.runMs(260);
  CHECK(rig.engine.tiltVoided());

  rig.strikeRel(+8.4f, 0.2f, 0.2f, 0.0f, 0.31f, 0.95f);
  CHECK_EQ(rig.zoneDeltaSum, +1);
  CHECK_EQ(rig.dial.offsetSeconds(), 3600);
  CHECK(rig.sawLogContaining("tilt: undid 60 min on edge tap"));

  rig.setTiltDeg(0.0f);
  rig.runMs(5000);
  CHECK_EQ(rig.dial.offsetSeconds(), 3600);

  rig.runMs(5500);
  CHECK_EQ(rig.dial.offsetSeconds(), 0);
}

// 6. Regression (1fda0ae + 864bd6a + a56af49) + non-blocking TILT_CALIBRATING:
// Desk tap resets offset to 0, ignores post-tap case ringing, and if picked up
// during the non-blocking 400 ms re-learn window, rejects the capture into
// TILT_VOIDED without corrupting |g| or nudging the clock.
void test_desk_tap_ringing_and_rejected_relearn() {
  SimRig rig;
  rig.setTiltDeg(0.0f);
  CHECK(rig.bootCalibrate());

  rig.sweepTilt(0.0f, -62.0f, 100);
  rig.sweepTilt(-62.0f, 0.0f, 100);
  rig.runMs(300);
  CHECK_EQ(rig.dial.offsetSeconds(), -3600);

  rig.strikeRel(0.2f, 0.3f, +7.4f, 0.80f, 0.31f, 0.95f);
  CHECK_EQ(rig.dial.offsetSeconds(), 0);
  for (int i = 0; i < 15; i++) {
    rig.setRawRel((i % 2 == 0) ? 0.80f : -0.80f, 0.31f, 0.95f);
    rig.runMs(10);
  }
  CHECK_EQ(rig.dial.offsetSeconds(), 0);

  // Settle until TILT_CALIBRATING begins at ~600 ms post-tap, then pick up and tilt!
  rig.setTiltDeg(0.0f);
  rig.runMs(460);
  CHECK_EQ(rig.engine.tiltState(), GestureEngine::TILT_CALIBRATING);

  for (int i = 0; i < 25; i++) {
    rig.setRawRel((i % 2 == 0) ? 0.9f : -0.9f, 0.2f, (i % 3 == 0) ? 0.2f : 1.3f);
    rig.runMs(20);
  }
  CHECK(rig.sawLogContaining("gestures: level not learned"));
  CHECK(rig.engine.tiltVoided());
  CHECK_EQ(rig.dial.offsetSeconds(), 0);

  // Set back down upright: rearms after 200 ms without false taps.
  int zonesBefore = rig.zoneDeltaSum;
  rig.setTiltDeg(0.0f);
  rig.runMs(600);
  CHECK(!rig.engine.tiltVoided());
  CHECK_EQ(rig.zoneDeltaSum, zonesBefore);
  CHECK_EQ(rig.dial.offsetSeconds(), 0);
}

// 7. Regression (d20be17 + e8a28de) + automatic modal stall recovery:
// Boot face-down -> single boot pass records screenFacingDown() -> modal portal
// stall latches face-down automatically with zero reset hooks -> turning upright
// calibrates after 600 ms settle + 400 ms incremental capture.
void test_boot_facedown_auto_stall_and_recalibration() {
  SimRig rig;
  rig.setRawRel(0.0f, 0.1f, -0.98f);
  CHECK(!rig.bootCalibrate());
  CHECK_EQ(rig.engine.tiltState(), GestureEngine::TILT_UNCALIBRATED);
  CHECK(rig.bootFacingDown());

  rig.runMs(3200);
  CHECK(rig.engine.faceDownHeldMs(rig.nowMs()) > 3000);

  // Simulate 180s blocking WiFi portal: even BEFORE the next sample arrives,
  // faceDownHeldMs() sees the >500ms stall and reports 0; and once samples
  // resume while still face-down, it stays latched!
  rig.advanceBlockedMs(180000);
  CHECK_EQ(rig.engine.faceDownHeldMs(rig.nowMs()), 0u);
  rig.runMs(500);
  CHECK_EQ(rig.engine.faceDownHeldMs(rig.nowMs()), 0u);

  // Turn upright: 600 ms settle + 400 ms incremental capture -> TILT_READY.
  rig.setTiltDeg(0.0f);
  rig.runMs(500);
  CHECK_EQ(rig.engine.tiltState(), GestureEngine::TILT_UNCALIBRATED);
  rig.runMs(200);
  CHECK_EQ(rig.engine.tiltState(), GestureEngine::TILT_CALIBRATING);
  rig.runMs(400);
  CHECK_EQ(rig.engine.tiltState(), GestureEngine::TILT_READY);

  rig.sweepTilt(0.0f, 32.0f, 80);
  rig.runMs(50);
  CHECK_EQ(rig.dial.offsetSeconds(), 60);
}

// 8. Regression (29a173c): uint32_t millis() wraparound across 0xFFFFFFFF -> 0x00000000.
void test_millis_rollover_49_days() {
  SimRig rig(0xFFFFFFFFu - 250u);
  rig.setTiltDeg(0.0f);
  CHECK(rig.bootCalibrate());
  CHECK(rig.nowMs() < 1000u);

  rig.advanceBlockedMs((0xFFFFFFFFu - 80u) - rig.nowMs());
  rig.setTiltDeg(0.0f);
  rig.runMs(250);  // clear post-stall void across 0xFFFFFFFF!
  rig.sweepTilt(0.0f, 32.0f, 40);
  rig.runMs(20);
  CHECK_EQ(rig.dial.offsetSeconds(), 60);

  // Wrap across 0xFFFFFFFF inside the non-blocking 60 ms tap-follow + 600 ms settle + 400 ms cal!
  rig.advanceBlockedMs((0xFFFFFFFFu - 25u) - rig.nowMs());
  rig.setTiltDeg(0.0f);
  rig.runMs(10);
  rig.strikeRel(0.1f, 0.3f, +7.4f);
  CHECK_EQ(rig.dial.offsetSeconds(), 0);
  rig.setTiltDeg(0.0f);
  rig.runMs(1200);
  CHECK_EQ(rig.engine.tiltState(), GestureEngine::TILT_READY);
}

// 9. dt-aware EMA consistency across 23 ms SPI frame-push gaps vs 1 ms polling.
void test_dt_aware_ema_across_spi_frame_gaps() {
  SimRig fast(1000), jittery(1000);
  fast.setTiltDeg(0.0f);
  jittery.setTiltDeg(0.0f);
  CHECK(fast.bootCalibrate());
  CHECK(jittery.bootCalibrate());

  // Step both rigs to 32 deg for 120 ms: one at 1 ms cadence, one in 24 ms chunks
  // (matching TFT_eSPI pushSprite blocking). Both should converge to ~32 deg and step +1m.
  fast.setTiltDeg(32.0f);
  jittery.setTiltDeg(32.0f);
  fast.runMs(120, 1);
  jittery.runMs(120, 24);

  CHECK(std::fabs(fast.engine.tiltDeg() - jittery.engine.tiltDeg()) < 2.0f);
  CHECK_EQ(fast.dial.offsetSeconds(), 60);
  CHECK_EQ(jittery.dial.offsetSeconds(), 60);
}

// 10. Offset clamp (+-7 days) and propped-tilt hold timeout (stops advancing at
// 30s and auto-resets 10s later if left leaning on an uneven surface).
void test_offset_clamp_and_propped_hold_timeout() {
  SimRig rig;
  rig.setTiltDeg(0.0f);
  CHECK(rig.bootCalibrate());

  // Hold deep forward tilt (+65 deg): reaches +7 days (604,800s = 168h) well
  // before 30s and clamps cleanly without overflowing.
  rig.sweepTilt(0.0f, 65.0f, 80);
  rig.runMs(25000);
  CHECK_EQ(rig.dial.offsetSeconds(), 7 * 86400);

  // Leave propped at +65 deg past 30s MAX_HOLD_MS + 10s IDLE_RESET_MS:
  // stepping stops at 30s and idle reset returns offset to 0!
  rig.runMs(16000);
  CHECK_EQ(rig.dial.offsetSeconds(), 0);

  // Bringing back to level and tilting again works normally.
  rig.sweepTilt(65.0f, 0.0f, 80);
  rig.runMs(100);
  rig.sweepTilt(0.0f, -30.0f, 80);
  rig.runMs(50);
  CHECK_EQ(rig.dial.offsetSeconds(), -60);
}

struct TraceResult {
  int32_t finalOffsetSec = 0;
  int zoneDeltaSum = 0;
  int deskTaps = 0;
  bool hasExpectOffset = false;
  int32_t expectOffsetSec = 0;
  bool hasExpectZoneDelta = false;
  int expectZoneDelta = 0;
  std::vector<std::string> logs;
};

static std::vector<std::string> *gTraceLogs = nullptr;
void traceLogSink(const char *line) {
  if (gTraceLogs) gTraceLogs->emplace_back(line);
}

bool replayCsvTrace(const std::string &path, TraceResult *out, bool verbose) {
  std::ifstream in(path);
  if (!in.is_open()) {
    std::fprintf(stderr, "could not open trace: %s\n", path.c_str());
    return false;
  }

  std::vector<TimedSample> rows;
  std::string line;
  while (std::getline(in, line)) {
    if (line.empty()) continue;
    if (line[0] == '#') {
      long val = 0;
      if (std::sscanf(line.c_str(), "# expect_offset_sec=%ld", &val) == 1) {
        out->hasExpectOffset = true;
        out->expectOffsetSec = static_cast<int32_t>(val);
      } else if (std::sscanf(line.c_str(), "# expect_zone_delta=%ld", &val) == 1) {
        out->hasExpectZoneDelta = true;
        out->expectZoneDelta = static_cast<int>(val);
      }
      continue;
    }
    if (line.find("ms,") == 0) continue;
    unsigned long ms = 0;
    float ax = 0, ay = 0, az = 0;
    if (std::sscanf(line.c_str(), "%lu,%f,%f,%f", &ms, &ax, &ay, &az) == 4) {
      rows.push_back(TimedSample{ static_cast<uint32_t>(ms), ax, ay, az });
    }
  }
  if (rows.empty()) {
    std::fprintf(stderr, "empty trace: %s\n", path.c_str());
    return false;
  }

  GestureEngine engine;
  DialController dial;
  gTraceLogs = &out->logs;
  engine.setLogger(traceLogSink);
  dial.setLogger(traceLogSink);

  uint32_t bootStart = rows[0].ms;
  engine.beginBootCalibration(bootStart);
  size_t idx = 0;
  while (idx < rows.size() && rows[idx].ms - bootStart < GestureEngine::NEUTRAL_CAPTURE_MS) {
    engine.pollSample(rows[idx].ms, rows[idx].ax, rows[idx].ay, rows[idx].az);
    idx++;
  }
  engine.finishBootCalibration();

  while (idx < rows.size()) {
    const TimedSample &s = rows[idx++];
    engine.pollSample(s.ms, s.ax, s.ay, s.az);
    TapKind tap = engine.takeTap();
    if (tap == TAP_DESK) out->deskTaps++;
    DialStepResult step = dial.update(s.ms, tap, engine.tiltDeg(), engine.tiltVoided());
    out->zoneDeltaSum += step.zoneDelta;
  }

  out->finalOffsetSec = dial.offsetSeconds();
  gTraceLogs = nullptr;

  if (verbose) {
    for (const auto &l : out->logs) std::printf("  %s\n", l.c_str());
    std::printf("trace %s: offset=%lds (%ldm) zoneDelta=%+d deskTaps=%d\n",
                path.c_str(), (long)out->finalOffsetSec,
                (long)(out->finalOffsetSec / 60), out->zoneDeltaSum, out->deskTaps);
  }
  return true;
}

void test_csv_traces(const std::vector<std::string> &tracePaths) {
  for (const auto &path : tracePaths) {
    TraceResult r;
    CHECK(replayCsvTrace(path, &r, false));
    if (r.hasExpectOffset) CHECK_EQ(r.finalOffsetSec, r.expectOffsetSec);
    if (r.hasExpectZoneDelta) CHECK_EQ(r.zoneDeltaSum, r.expectZoneDelta);
  }
}

}  // namespace

int main(int argc, char **argv) {
  if (argc == 3 && std::strcmp(argv[1], "--replay") == 0) {
    TraceResult r;
    if (!replayCsvTrace(argv[2], &r, true)) return 1;
    return 0;
  }

  std::vector<std::string> traceFiles;
  for (int i = 1; i < argc; i++) {
    traceFiles.emplace_back(argv[i]);
  }

  test_shallow_minute_and_hysteresis();
  test_deep_tilt_passthrough_and_downshift();
  test_hold_acceleration();
  test_past_vertical_wobble_voids_until_level();
  test_edge_tap_undoes_swing_across_yz_pitch();
  test_desk_tap_ringing_and_rejected_relearn();
  test_boot_facedown_auto_stall_and_recalibration();
  test_millis_rollover_49_days();
  test_dt_aware_ema_across_spi_frame_gaps();
  test_offset_clamp_and_propped_hold_timeout();
  if (!traceFiles.empty()) {
    test_csv_traces(traceFiles);
  }

  if (failures > 0) {
    std::fprintf(stderr, "%d test failure(s)\n", failures);
    return 1;
  }
  std::printf("OK: 10 unit suites + %zu trace fixture(s) passed\n", traceFiles.size());
  return 0;
}
