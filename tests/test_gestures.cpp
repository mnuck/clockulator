#include "dial.h"
#include "gesture_engine.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

namespace {

static constexpr float PI_F = 3.14159265358979323846f;

struct TimedSample {
  uint32_t ms;
  float ax, ay, az;
};

// Virtual IMU + clock harness that drives GestureEngine + DialController
// identically to setup()/loop() on the board, including when captureNeutral()
// or classifyImpact() pulls samples directly through ImuSampleSource.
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

  ImuSampleSource source() {
    return ImuSampleSource{ this, &SimRig::cbNowMs, &SimRig::cbReadAccel };
  }

  // Resting board orientation on the desk (~18 deg back-slant in Y-Z, matching
  // measured hardware readings g ~ (0, +0.31, +0.95) scaled by |g|).
  void setTiltDeg(float xTiltDeg, float yPitchDeg = 18.0f) {
    float rx = xTiltDeg * PI_F / 180.0f;
    float ry = yPitchDeg * PI_F / 180.0f;
    // Unit vector tilted by rx in the X-Z plane relative to resting (0, sin(ry), cos(ry)).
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
    return engine.captureNeutral(source());
  }

  bool bootFacingDown() {
    return engine.measureScreenFacingDown(source());
  }

  // Advance simulation by durationMs at 1 kHz, running one loop() iteration per ms.
  void runMs(uint32_t durationMs) {
    ImuSampleSource src = source();
    for (uint32_t i = 0; i < durationMs; i++) {
      nowMs_ += 1;
      engine.pollSample(nowMs_, curAx_, curAy_, curAz_, src);
      DialStepResult r = dial.update(nowMs_, engine.takeTap(),
                                     engine.tiltDeg(), engine.tiltVoided());
      zoneDeltaSum += r.zoneDelta;
      if (r.zoneDelta != 0) zoneSteps.push_back(r.zoneDelta);
    }
  }

  // Linearly sweep X tilt from startDeg to endDeg over durationMs.
  void sweepTilt(float startDeg, float endDeg, uint32_t durationMs, float yPitchDeg = 18.0f) {
    for (uint32_t i = 1; i <= durationMs; i++) {
      float t = static_cast<float>(i) / static_cast<float>(durationMs);
      setTiltDeg(startDeg + (endDeg - startDeg) * t, yPitchDeg);
      runMs(1);
    }
  }

  // Deliver a 60 ms impact pulse (trigger sample + follow samples) while
  // allowing classifyImpact() to consume the follow window through ImuSampleSource.
  void strikeRel(float peakRx, float peakRy, float peakRz,
                 float postRx = 0.0f, float postRy = 0.31f, float postRz = 0.95f) {
    queued_.clear();
    // 25 ms rising/peak impulse, then 45 ms decay into post-strike orientation.
    for (uint32_t k = 1; k <= 70; k++) {
      float w = (k <= 15) ? (static_cast<float>(k) / 15.0f)
              : (k <= 25) ? 1.0f
                          : 0.0f;
      float rx = postRx + (peakRx - postRx) * w;
      float ry = postRy + (peakRy - postRy) * w;
      float rz = postRz + (peakRz - postRz) * w;
      queued_.push_back(TimedSample{ nowMs_ + k, scale_ * rx, scale_ * ry, scale_ * rz });
    }
    curAx_ = scale_ * postRx;
    curAy_ = scale_ * postRy;
    curAz_ = scale_ * postRz;

    // Trigger sample on loop():
    ImuSampleSource src = source();
    nowMs_ += 1;
    float trigAx = scale_ * (postRx + (peakRx - postRx) * 0.6f);
    float trigAy = scale_ * (postRy + (peakRy - postRy) * 0.6f);
    float trigAz = scale_ * (postRz + (peakRz - postRz) * 0.6f);
    // Ensure trigger exceeds 2.5 * |g|
    if (std::sqrt(trigAx*trigAx + trigAy*trigAy + trigAz*trigAz) <= 2.6f * scale_) {
      trigAx = scale_ * peakRx * 0.8f;
      trigAy = scale_ * peakRy * 0.8f;
      trigAz = scale_ * peakRz * 0.8f;
    }
    engine.pollSample(nowMs_, trigAx, trigAy, trigAz, src);
    DialStepResult r = dial.update(nowMs_, engine.takeTap(),
                                   engine.tiltDeg(), engine.tiltVoided());
    zoneDeltaSum += r.zoneDelta;
    if (r.zoneDelta != 0) zoneSteps.push_back(r.zoneDelta);
    queued_.clear();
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
  static uint32_t cbNowMs(void *ctx) {
    return static_cast<SimRig *>(ctx)->nowMs_;
  }

  static bool cbReadAccel(float *ax, float *ay, float *az, void *ctx) {
    SimRig *self = static_cast<SimRig *>(ctx);
    if (!self->queued_.empty()) {
      TimedSample s = self->queued_.front();
      self->queued_.pop_front();
      self->nowMs_ = s.ms;
      *ax = s.ax; *ay = s.ay; *az = s.az;
      return true;
    }
    self->nowMs_ += 1;
    *ax = self->curAx_;
    *ay = self->curAy_;
    *az = self->curAz_;
    return true;
  }

  static void onLog(const char *line) {
    if (activeRig_) activeRig_->logs.emplace_back(line);
  }

  static SimRig *activeRig_;

  uint32_t nowMs_;
  float scale_;
  float curAx_ = 0.0f, curAy_ = 0.15f, curAz_ = 0.45f;
  std::deque<TimedSample> queued_;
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
  CHECK_EQ(rig.dial.offsetSeconds(), 0);

  // 16 deg handling glance stays below 20 deg entry threshold.
  rig.sweepTilt(0.0f, 16.0f, 80);
  rig.runMs(300);
  CHECK_EQ(rig.dial.offsetSeconds(), 0);

  // Deliberate ~30 deg shallow tilt enters minutes and steps +60s once.
  rig.sweepTilt(16.0f, 30.0f, 60);
  rig.runMs(100);
  CHECK_EQ(rig.dial.offsetSeconds(), 60);

  // Relaxing to 15 deg stays above 12 deg exit hysteresis (does not re-enter on small wobble).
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

  // Same in the reverse direction (-1h 00m back to 0).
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
  // Hold for 3000 ms: initial 1 step + integral of ramp (2->10 Hz over 2.5s = 15 steps)
  // + 0.5s at 10 Hz (= 5 steps) -> ~20-21 minutes.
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

  // Tilt to 65 deg (+1h), then overshoot to 105 deg.
  rig.sweepTilt(0.0f, 105.0f, 150);
  CHECK(rig.engine.tiltVoided());
  int32_t afterOvershoot = rig.dial.offsetSeconds();
  CHECK_EQ(afterOvershoot, 3600);

  // Wobble 20 times across 90 deg (between 75 deg and 105 deg) over 2 seconds.
  for (int i = 0; i < 20; i++) {
    rig.sweepTilt(105.0f, 75.0f, 50);
    rig.sweepTilt(75.0f, 105.0f, 50);
  }
  CHECK(rig.engine.tiltVoided());
  CHECK_EQ(rig.dial.offsetSeconds(), 3600);

  // Swing briefly through level for 50 ms (< 200 ms TILT_REARM_MS), then back to 50 deg.
  rig.setTiltDeg(0.0f);
  rig.runMs(50);
  CHECK(rig.engine.tiltVoided());
  rig.setTiltDeg(50.0f);
  rig.runMs(200);
  CHECK_EQ(rig.dial.offsetSeconds(), 3600);

  // Hold level for >= 250 ms to rearm cleanly.
  rig.setTiltDeg(0.0f);
  rig.runMs(300);
  CHECK(!rig.engine.tiltVoided());
}

// 5. Regression (e7b7061 + f1af751 + d71d561 + Commit 1 fix):
// Swinging from an existing offset into an edge tap, even with >200 ms of steep
// Y-Z hand rotation mid-swing, undoes the swing tilt and refreshes idle timer.
void test_edge_tap_undoes_swing_across_yz_pitch() {
  SimRig rig;
  rig.setTiltDeg(0.0f);
  CHECK(rig.bootCalibrate());

  // Dial +1h deliberately, then rest level for 9.2s (< 10s IDLE_RESET_MS).
  rig.sweepTilt(0.0f, 62.0f, 100);
  rig.sweepTilt(62.0f, 0.0f, 100);
  rig.runMs(9200);
  CHECK_EQ(rig.dial.offsetSeconds(), 3600);

  // Pick up and swing toward right edge: passes through minutes + hours (+7200),
  // then pitches steeply in Y-Z (ay dominant) for 260 ms (> 200 ms GESTURE_END_MS)
  // while lining up the strike.
  rig.sweepTilt(0.0f, 65.0f, 100);
  CHECK_EQ(rig.dial.offsetSeconds(), 7200);
  rig.setRawRel(0.10f, 0.96f, 0.10f);  // xzMag/|a| < 0.5 -> enters VOIDED
  rig.runMs(260);
  CHECK(rig.engine.tiltVoided());

  // Strike right edge (+X impulse) and return upright.
  rig.strikeRel(+8.4f, 0.2f, 0.2f, 0.0f, 0.31f, 0.95f);
  CHECK_EQ(rig.zoneDeltaSum, +1);
  CHECK_EQ(rig.dial.offsetSeconds(), 3600);
  CHECK(rig.sawLogContaining("tilt: undid 60 min on edge tap"));

  // Rest another 5 seconds: idle timer was refreshed by the edge tap, so +1h remains!
  rig.setTiltDeg(0.0f);
  rig.runMs(5000);
  CHECK_EQ(rig.dial.offsetSeconds(), 3600);

  // After >10s untouched from the edge tap, auto-resets to 0.
  rig.runMs(5500);
  CHECK_EQ(rig.dial.offsetSeconds(), 0);
}

// 6. Regression (1fda0ae + 864bd6a + a56af49):
// Desk tap resets offset to 0, ignores post-tap case ringing, and rejects a
// moving post-tap re-learn without corrupting |g| or firing false taps.
void test_desk_tap_ringing_and_rejected_relearn() {
  SimRig rig;
  rig.setTiltDeg(0.0f);
  CHECK(rig.bootCalibrate());

  rig.sweepTilt(0.0f, -62.0f, 100);
  rig.sweepTilt(-62.0f, 0.0f, 100);
  rig.runMs(300);
  CHECK_EQ(rig.dial.offsetSeconds(), -3600);

  // Flat desk strike (+Z impulse), followed by 150 ms of 0.8g sideways case ringing.
  rig.strikeRel(0.2f, 0.3f, +7.4f, 0.80f, 0.31f, 0.95f);
  CHECK_EQ(rig.dial.offsetSeconds(), 0);
  for (int i = 0; i < 15; i++) {
    rig.setRawRel((i % 2 == 0) ? 0.80f : -0.80f, 0.31f, 0.95f);
    rig.runMs(10);
  }
  CHECK_EQ(rig.dial.offsetSeconds(), 0);

  // Now simulate picking the device up right as the 600 ms settle finishes so
  // captureNeutral() sees unsteady motion and rejects the capture.
  rig.setTiltDeg(0.0f);
  rig.runMs(440);
  // At ~590 ms post-tap, start shaking/rotating across the 600 ms re-learn mark:
  for (int i = 0; i < 30; i++) {
    rig.setRawRel((i % 2 == 0) ? 0.9f : -0.9f, 0.2f, (i % 3 == 0) ? 0.2f : 1.3f);
    rig.runMs(20);
  }
  CHECK(rig.sawLogContaining("gestures: level not learned"));

  // Once set back down still at rest, no phantom taps fire and normal tilt still works.
  int zonesBefore = rig.zoneDeltaSum;
  rig.setTiltDeg(0.0f);
  rig.runMs(1200);
  CHECK_EQ(rig.zoneDeltaSum, zonesBefore);
  CHECK_EQ(rig.dial.offsetSeconds(), 0);
}

// 7. Regression (d20be17 + e8a28de + Commit 1 fix):
// Boot face-down -> portal hold & latch -> turn upright -> auto-calibrate after 600 ms.
void test_boot_facedown_portal_and_upright_recalibration() {
  SimRig rig;
  rig.setRawRel(0.0f, 0.1f, -0.98f);
  CHECK(!rig.bootCalibrate());
  CHECK_EQ(rig.engine.tiltState(), GestureEngine::TILT_UNCALIBRATED);
  CHECK(rig.bootFacingDown());

  // Hold face-down for 3.2s -> triggers portal hold threshold (>3000 ms).
  rig.runMs(3200);
  CHECK(rig.engine.faceDownHeldMs(rig.nowMs()) > 3000);

  // Simulate 180s modal WiFi portal closing while device is STILL face-down.
  rig.advanceBlockedMs(180000);
  rig.engine.resetFaceDown();
  rig.runMs(500);
  // Must stay latched (0 ms held) rather than immediately re-entering portal!
  CHECK_EQ(rig.engine.faceDownHeldMs(rig.nowMs()), 0u);

  // Turn upright on desk: waits 600 ms settle, then calibrates automatically.
  rig.setTiltDeg(0.0f);
  rig.runMs(400);
  CHECK_EQ(rig.engine.tiltState(), GestureEngine::TILT_UNCALIBRATED);
  rig.runMs(700);
  CHECK_EQ(rig.engine.tiltState(), GestureEngine::TILT_READY);

  // Tilt now works normally without needing a desk tap or reboot.
  rig.sweepTilt(0.0f, 32.0f, 80);
  rig.runMs(50);
  CHECK_EQ(rig.dial.offsetSeconds(), 60);
}

// 8. Regression (29a173c): uint32_t millis() wraparound across 0xFFFFFFFF -> 0x00000000.
void test_millis_rollover_49_days() {
  // Start 250 ms before 32-bit unsigned rollover so boot capture wraps mid-window!
  SimRig rig(0xFFFFFFFFu - 250u);
  rig.setTiltDeg(0.0f);
  CHECK(rig.bootCalibrate());
  CHECK(rig.nowMs() < 1000u);  // wrapped past 0!

  // Step +1m, then start a desk tap 30 ms before ANOTHER rollover!
  rig.advanceBlockedMs((0xFFFFFFFFu - 30u) - rig.nowMs());
  rig.setTiltDeg(0.0f);
  rig.runMs(10);
  rig.sweepTilt(0.0f, 32.0f, 15);
  CHECK_EQ(rig.dial.offsetSeconds(), 60);

  // Desk tap wraps across 0xFFFFFFFF inside classifyImpact() and TILT_SETTLING!
  rig.strikeRel(0.1f, 0.3f, +7.4f);
  CHECK_EQ(rig.dial.offsetSeconds(), 0);
  rig.setTiltDeg(0.0f);
  rig.runMs(1200);
  CHECK_EQ(rig.engine.tiltState(), GestureEngine::TILT_READY);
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

struct CsvPlaybackCtx {
  const std::vector<TimedSample> *rows;
  size_t idx;
  uint32_t curMs;
};

uint32_t csvNowMs(void *ctx) {
  return static_cast<CsvPlaybackCtx *>(ctx)->curMs;
}

bool csvReadAccel(float *ax, float *ay, float *az, void *ctx) {
  CsvPlaybackCtx *c = static_cast<CsvPlaybackCtx *>(ctx);
  if (c->idx >= c->rows->size()) {
    c->curMs += 1000;  // advance past capture window if EOF reached
    return false;
  }
  const TimedSample &s = (*c->rows)[c->idx++];
  c->curMs = s.ms;
  *ax = s.ax; *ay = s.ay; *az = s.az;
  return true;
}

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
    if (line.find("ms,") == 0) continue;  // header row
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

  CsvPlaybackCtx ctx{ &rows, 0, rows[0].ms };
  ImuSampleSource src{ &ctx, csvNowMs, csvReadAccel };

  // Boot calibration consumes the first 400 ms from the trace just like gesturesBegin().
  engine.captureNeutral(src);

  while (ctx.idx < rows.size()) {
    const TimedSample &s = rows[ctx.idx++];
    ctx.curMs = s.ms;
    engine.pollSample(s.ms, s.ax, s.ay, s.az, src);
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
  test_boot_facedown_portal_and_upright_recalibration();
  test_millis_rollover_49_days();
  if (!traceFiles.empty()) {
    test_csv_traces(traceFiles);
  }

  if (failures > 0) {
    std::fprintf(stderr, "%d test failure(s)\n", failures);
    return 1;
  }
  std::printf("OK: 8 unit suites + %zu trace fixture(s) passed\n", traceFiles.size());
  return 0;
}
