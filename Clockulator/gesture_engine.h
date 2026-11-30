#ifndef CLOCKULATOR_GESTURE_ENGINE_H
#define CLOCKULATOR_GESTURE_ENGINE_H

#include <stdint.h>

enum TapKind {
  TAP_NONE = 0,
  TAP_DESK,    // flat on the desk: reset to real time
  TAP_LEFT,    // left edge struck: previous timezone
  TAP_RIGHT,   // right edge struck: next timezone
};

typedef void (*ClockLogFn)(const char *line);

// Pure accelerometer gesture and orientation state machine, independent of
// Wire/SensorLib/Arduino so recorded traces and edge cases can run on the host.
//
// pollSample() processes one reading at a time and never blocks: both the 60 ms
// impact peak window and the 400 ms neutral calibration window are accumulated
// across calls, and large timestamp gaps (such as returning from a modal setup
// portal) automatically reseed the filter and latch face-down detection.
class GestureEngine {
public:
  static const uint32_t NEUTRAL_CAPTURE_MS = 400;

  enum TiltState {
    TILT_UNCALIBRATED = 0,  // waiting for upright stillness to learn level and |g|
    TILT_SETTLING,          // holding tilt at zero after a desk tap before re-learning
    TILT_CALIBRATING,       // accumulating samples over NEUTRAL_CAPTURE_MS
    TILT_READY,             // calibrated and inside the deadband
    TILT_ACTIVE,            // actively reporting tilt outside the deadband
    TILT_VOIDED,            // suppressed by steep handling or an edge tap until held level
  };

  enum FaceDownState {
    FD_UP = 0,
    FD_HELD,
    FD_LATCHED,             // suppressed after a modal stall until turned upright
  };

  void setLogger(ClockLogFn fn) { logFn_ = fn; }

  // Boot helper: call beginBootCalibration(), feed startup samples through
  // pollSample() for NEUTRAL_CAPTURE_MS, then call finishBootCalibration().
  // Records both initial neutral (if upright and still) and boot az/|a|.
  void beginBootCalibration(uint32_t startMs);
  bool finishBootCalibration();
  bool screenFacingDown() const;

  void pollSample(uint32_t nowMs, float ax, float ay, float az);

  float tiltDeg() const { return curTilt_; }
  bool tiltVoided() const { return tiltState_ == TILT_VOIDED; }
  TiltState tiltState() const { return tiltState_; }
  bool calibrated() const { return haveCalibration_; }

  uint32_t faceDownHeldMs(uint32_t nowMs) const;
  float gravityZRatio() const;

  TapKind takeTap();

private:
  struct NeutralAccum {
    float sx = 0.0f, sy = 0.0f, sz = 0.0f, sm = 0.0f;
    float minM = 1e9f, maxM = 0.0f;
    int n = 0;

    void reset() {
      sx = sy = sz = sm = 0.0f;
      minM = 1e9f;
      maxM = 0.0f;
      n = 0;
    }
  };

  void logf(const char *fmt, ...) const __attribute__((format(printf, 2, 3)));
  void enterVoided();
  void startCalibration(uint32_t nowMs);
  void addCalibrationSample(float ax, float ay, float az);
  bool finishCalibration();

  ClockLogFn logFn_ = nullptr;

  float gx0_ = 0.0f, gy0_ = 0.0f, gz0_ = 1.0f, gMag_ = 1.0f;
  float neutralAngle_ = 0.0f;
  bool haveCalibration_ = false;

  float fax_ = 0.0f, fay_ = 0.0f, faz_ = 1.0f;
  bool reseedEma_ = true;
  uint32_t lastSampleMs_ = 0;
  bool haveSampleMs_ = false;

  TiltState tiltState_ = TILT_UNCALIBRATED;
  uint32_t stateSince_ = 0;
  bool timerArmed_ = false;
  float curTilt_ = 0.0f;

  NeutralAccum cal_;
  bool bootPass_ = false;
  bool bootRatioValid_ = false;
  float bootAzRatio_ = 0.0f;
  int bootSamples_ = 0;

  FaceDownState faceDownState_ = FD_UP;
  uint32_t faceDownSince_ = 0;

  bool tapFollowing_ = false;
  uint32_t impactStartMs_ = 0;
  float bestImpact_ = 0.0f;
  float bestAx_ = 0.0f;
  float bestAz_ = 0.0f;

  TapKind pendingTap_ = TAP_NONE;
  uint32_t lastTapMs_ = 0;
  bool haveTapMs_ = false;
};

#endif
