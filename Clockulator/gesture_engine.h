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

struct ImuSampleSource {
  void *ctx;
  uint32_t (*nowMs)(void *ctx);
  bool (*readAccel)(float *ax, float *ay, float *az, void *ctx);
};

// Pure accelerometer gesture and orientation state machine, independent of
// Wire/SensorLib/Arduino so recorded traces and edge cases can run on the host.
//
// All thresholds are ratios of the measured resting gravity |g| rather than
// absolute g values, because the QMI8658 does not reliably honour its
// configured full-scale range.
class GestureEngine {
public:
  enum TiltState {
    TILT_UNCALIBRATED = 0,  // waiting for upright stillness to learn level and |g|
    TILT_SETTLING,          // holding tilt at zero after a desk tap before re-learning
    TILT_READY,             // calibrated and inside the deadband
    TILT_ACTIVE,            // actively reporting tilt outside the deadband
    TILT_VOIDED,            // suppressed by steep handling or an edge tap until held level
  };

  enum FaceDownState {
    FD_UP = 0,
    FD_HELD,
    FD_LATCHED,             // suppressed after portal exit until turned upright
  };

  void setLogger(ClockLogFn fn) { logFn_ = fn; }

  bool captureNeutral(const ImuSampleSource &src);
  bool measureScreenFacingDown(const ImuSampleSource &src);
  void pollSample(uint32_t nowMs, float ax, float ay, float az, const ImuSampleSource &src);

  float tiltDeg() const { return curTilt_; }
  bool tiltVoided() const { return tiltState_ == TILT_VOIDED; }
  TiltState tiltState() const { return tiltState_; }

  uint32_t faceDownHeldMs(uint32_t nowMs) const {
    return (faceDownState_ == FD_HELD) ? (nowMs - faceDownSince_) : 0;
  }
  void resetFaceDown();
  float gravityZRatio() const;

  TapKind takeTap();

private:
  void logf(const char *fmt, ...) const __attribute__((format(printf, 2, 3)));
  void enterVoided();
  TapKind classifyImpact(float ax, float ay, float az, float amag, const ImuSampleSource &src);

  ClockLogFn logFn_ = nullptr;

  float gx0_ = 0.0f, gy0_ = 0.0f, gz0_ = 1.0f, gMag_ = 1.0f;
  float neutralAngle_ = 0.0f;
  float fax_ = 0.0f, fay_ = 0.0f, faz_ = 1.0f;
  bool reseedEma_ = false;

  TiltState tiltState_ = TILT_UNCALIBRATED;
  uint32_t stateSince_ = 0;
  bool timerArmed_ = false;
  bool relearnAfterSettle_ = false;
  float curTilt_ = 0.0f;

  FaceDownState faceDownState_ = FD_UP;
  uint32_t faceDownSince_ = 0;

  TapKind pendingTap_ = TAP_NONE;
  uint32_t lastTapMs_ = 0;
  bool haveTapMs_ = false;
};

#endif
