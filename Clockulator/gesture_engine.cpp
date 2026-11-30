#include "gesture_engine.h"

#include <math.h>
#include <stdarg.h>
#include <stdio.h>

// ---------------------------------------------------------------------------
// Tuning. Measured on the Waveshare ESP32-S3-LCD-1.3, not from a datasheet.
//
// Thresholds are multiples of the measured resting gravity.
// ---------------------------------------------------------------------------

// Tilt is read about the X axis (the ax/az plane). Measured: a deliberate tilt
// swings this +-50 deg while Y moves under 9 deg. Forward reads positive.
static const int8_t TILT_SIGN = +1;

// Hysteresis, not a single edge: with one threshold the reading chatters across
// it while the device settles, and since entering a gear steps the clock
// immediately, every crossing nudged the time by a minute. A deliberate tilt
// has to reach ENTER to start, and stays live until it falls below EXIT.
static const float TILT_ENTER_DEG = 20.0f;
static const float TILT_EXIT_DEG  = 12.0f;

// Once void (see TiltState), tilt comes back only after this long near level.
// An edge strike swings the filter through level for a sample or two, which
// must not count.
static const uint32_t TILT_REARM_MS = 200;

// Tap, normalised by resting gravity.
static const float TAP_TRIGGER_REL = 2.5f;
static const uint32_t TAP_REFRACTORY_MS = 400;
static const uint32_t TAP_FOLLOW_MS = 60;   // track the impact to find its true peak

static const uint32_t NEUTRAL_SETTLE_MS = 600;

// A polling gap longer than this means loop() was blocked (for example in the
// WiFi setup portal). Reseed the filter, discard pre-stall timers, and latch
// face-down detection until the device is turned upright.
static const uint32_t MODAL_STALL_MS = 500;

// az/|a| needed to take the current orientation as level. Resting reads about
// 0.95. Shared by the upright wait and finishCalibration().
static const float UPRIGHT_MIN = 0.70f;

// Time-aware EMA time constant (~15.3 ms gives alpha = 0.15 at ~370 Hz polling,
// matching the original fixed-alpha filter while staying consistent across
// 1 kHz idle loops and 23 ms SPI display pushes).
static const float EMA_TAU_MS = 15.3f;
static const float EMA_MIN_ALPHA = 1.0f / (EMA_TAU_MS + 1.0f);
static const float PI_F = 3.14159265358979323846f;

void GestureEngine::logf(const char *fmt, ...) const {
  if (!logFn_) return;
  char buf[128];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(buf, sizeof buf, fmt, ap);
  va_end(ap);
  logFn_(buf);
}

void GestureEngine::enterVoided() {
  if (tiltState_ != TILT_VOIDED) logf("tilt: void until level");
  tiltState_ = TILT_VOIDED;
  timerArmed_ = false;
  curTilt_ = 0.0f;
}

void GestureEngine::startCalibration(uint32_t nowMs) {
  cal_.reset();
  tiltState_ = TILT_CALIBRATING;
  stateSince_ = nowMs;
  timerArmed_ = false;
  curTilt_ = 0.0f;
}

void GestureEngine::addCalibrationSample(float ax, float ay, float az) {
  float m = sqrtf(ax*ax + ay*ay + az*az);
  cal_.sx += ax;
  cal_.sy += ay;
  cal_.sz += az;
  cal_.sm += m;
  if (m < cal_.minM) cal_.minM = m;
  if (m > cal_.maxM) cal_.maxM = m;
  cal_.n++;
}

// Average gravity while the device sits still, and take that as level. Also
// records |g|, which every threshold is scaled against. All checks are
// dimensionless ratios so they stay immune to the QMI8658's range quirk.
// Rejects non-upright or moving captures so boot handling, face-down boot, or
// picking the device up right after a desk tap cannot corrupt neutral or |g|.
bool GestureEngine::finishCalibration() {
  if (bootPass_) {
    bootPass_ = false;
    if (cal_.n > 0 && cal_.sm > 0.0f) {
      bootAzRatio_ = (cal_.sz / cal_.n) / (cal_.sm / cal_.n);
      bootSamples_ = cal_.n;
      bootRatioValid_ = true;
    }
  }

  if (cal_.n < 10 || cal_.sm <= 0.0f) {
    logf("gestures: level not learned, n=%d", cal_.n);
    tiltState_ = haveCalibration_ ? TILT_VOIDED : TILT_UNCALIBRATED;
    timerArmed_ = false;
    return false;
  }

  float ax0 = cal_.sx / cal_.n;
  float ay0 = cal_.sy / cal_.n;
  float az0 = cal_.sz / cal_.n;
  float meanM = cal_.sm / cal_.n;
  float m = sqrtf(ax0*ax0 + ay0*ay0 + az0*az0);
  if (m <= 0.05f) {
    tiltState_ = haveCalibration_ ? TILT_VOIDED : TILT_UNCALIBRATED;
    timerArmed_ = false;
    return false;
  }

  float upright = az0 / m;                        // must be upright (~45 deg)
  float steady  = m / meanM;                      // falls if rotated during capture
  float spread  = (cal_.maxM - cal_.minM) / meanM; // rises if moving or vibrating
  if (upright < UPRIGHT_MIN || steady < 0.97f || spread > 0.25f) {
    logf("gestures: level not learned, upright %.2f steady %.3f spread %.2f",
         upright, steady, spread);
    // If re-learning after a desk tap failed because the device was picked up,
    // keep the previous calibration and void tilt until set back down level.
    tiltState_ = haveCalibration_ ? TILT_VOIDED : TILT_UNCALIBRATED;
    timerArmed_ = false;
    return false;
  }

  gx0_ = ax0;
  gy0_ = ay0;
  gz0_ = az0;
  gMag_ = m;
  neutralAngle_ = atan2f(gx0_, gz0_);
  fax_ = gx0_;
  fay_ = gy0_;
  faz_ = gz0_;
  reseedEma_ = false;
  haveCalibration_ = true;
  tiltState_ = TILT_READY;
  timerArmed_ = false;
  curTilt_ = 0.0f;
  return true;
}

void GestureEngine::beginBootCalibration(uint32_t startMs) {
  bootPass_ = true;
  bootRatioValid_ = false;
  bootAzRatio_ = 0.0f;
  bootSamples_ = 0;
  startCalibration(startMs);
}

bool GestureEngine::finishBootCalibration() {
  if (tiltState_ == TILT_CALIBRATING) {
    return finishCalibration();
  }
  bootPass_ = false;
  return haveCalibration_;
}

bool GestureEngine::screenFacingDown() const {
  if (!bootRatioValid_) return false;
  logf("orientation: az/|a| = %+.2f (face-down below -0.50), n=%d",
       bootAzRatio_, bootSamples_);
  return bootAzRatio_ < -0.5f;   // gravity pointing out through the screen
}

void GestureEngine::pollSample(uint32_t now, float ax, float ay, float az) {
  bool stalled = haveSampleMs_ && (now - lastSampleMs_ > MODAL_STALL_MS);
  uint32_t dtMs = haveSampleMs_ ? (now - lastSampleMs_) : 0;
  lastSampleMs_ = now;
  haveSampleMs_ = true;

  if (stalled) {
    reseedEma_ = true;
    tapFollowing_ = false;
    timerArmed_ = false;
    curTilt_ = 0.0f;
    faceDownState_ = FD_LATCHED;
    if (tiltState_ == TILT_CALIBRATING && bootPass_) {
      bootPass_ = false;
    }
    tiltState_ = haveCalibration_ ? TILT_VOIDED : TILT_UNCALIBRATED;
  }

  float amag = sqrtf(ax*ax + ay*ay + az*az);

  // --- tap (60 ms incremental peak follow) -------------------------------
  if (tapFollowing_) {
    if (now - impactStartMs_ < TAP_FOLLOW_MS) {
      if (amag > bestImpact_) {
        bestImpact_ = amag;
        bestAx_ = ax;
        bestAz_ = az;
      }
      return;
    }

    tapFollowing_ = false;
    float dx = (bestAx_ - gx0_) / gMag_;
    float dz = (bestAz_ - gz0_) / gMag_;
    TapKind kind = (fabsf(dx) > fabsf(dz))
                       ? ((dx < 0.0f) ? TAP_LEFT : TAP_RIGHT)
                       : TAP_DESK;
    lastTapMs_ = now;
    haveTapMs_ = true;
    pendingTap_ = kind;
    // A flat desk tap means the device is sitting where it belongs, so re-learn
    // level once the impact settles. An edge strike happens in the hand, so
    // void tilt (which also cancels any in-flight calibration or settle).
    if (kind == TAP_DESK) {
      tiltState_ = TILT_SETTLING;
      stateSince_ = now;
      timerArmed_ = false;
      curTilt_ = 0.0f;
    } else {
      enterVoided();
    }
  } else if (haveCalibration_ &&
             amag > TAP_TRIGGER_REL * gMag_ &&
             (!haveTapMs_ || now - lastTapMs_ > TAP_REFRACTORY_MS)) {
    tapFollowing_ = true;
    impactStartMs_ = now;
    bestImpact_ = amag;
    bestAx_ = ax;
    bestAz_ = az;
    curTilt_ = 0.0f;
    return;
  }

  // --- dt-aware filter & face-down ---------------------------------------
  if (reseedEma_) {
    fax_ = ax;
    fay_ = ay;
    faz_ = az;
    reseedEma_ = false;
  } else {
    float alpha = (dtMs == 0)
                      ? EMA_MIN_ALPHA
                      : (static_cast<float>(dtMs) / (EMA_TAU_MS + static_cast<float>(dtMs)));
    fax_ += (ax - fax_) * alpha;
    fay_ += (ay - fay_) * alpha;
    faz_ += (az - faz_) * alpha;
  }

  float m = sqrtf(fax_*fax_ + fay_*fay_ + faz_*faz_);
  bool down = (m > 0.05f) && (faz_ / m < -0.5f);
  if (!down) {
    faceDownState_ = FD_UP;
  } else if (faceDownState_ == FD_UP) {
    faceDownState_ = FD_HELD;
    faceDownSince_ = now;
  }

  // --- calibration & tilt state machine ----------------------------------
  if (tiltState_ == TILT_CALIBRATING) {
    addCalibrationSample(ax, ay, az);
    if (now - stateSince_ >= NEUTRAL_CAPTURE_MS) {
      finishCalibration();
    }
    return;
  }

  if (tiltState_ == TILT_UNCALIBRATED) {
    if (m > 0.05f && faz_ / m >= UPRIGHT_MIN) {
      if (!timerArmed_) {
        timerArmed_ = true;
        stateSince_ = now;
      } else if (now - stateSince_ >= NEUTRAL_SETTLE_MS) {
        startCalibration(now);
        addCalibrationSample(ax, ay, az);
      }
    } else {
      timerArmed_ = false;
    }
    return;
  }

  if (tiltState_ == TILT_SETTLING) {
    if (now - stateSince_ < NEUTRAL_SETTLE_MS) return;
    startCalibration(now);
    addCalibrationSample(ax, ay, az);
    return;
  }

  // Pitching toward vertical in the Y-Z plane shrinks the X-Z projection into
  // noise, making atan2f(fax, faz) swing wildly. Void tilt whenever <50% of
  // gravity lies in X-Z (~60 deg pitch) or X tilt exceeds vertical (90 deg).
  float xzMag = hypotf(fax_, faz_);
  bool outOfPlane = (m <= 0.05f || xzMag / m < 0.5f);
  float deg = 0.0f;
  if (!outOfPlane) {
    float a = atan2f(fax_, faz_) - neutralAngle_;
    while (a >  PI_F) a -= 2.0f * PI_F;
    while (a < -PI_F) a += 2.0f * PI_F;
    deg = TILT_SIGN * a * 180.0f / PI_F;
  }

  if (outOfPlane || fabsf(deg) > 90.0f) {
    enterVoided();
    return;
  }

  switch (tiltState_) {
    case TILT_VOIDED:
      if (fabsf(deg) >= TILT_EXIT_DEG) {
        timerArmed_ = false;
      } else if (!timerArmed_) {
        timerArmed_ = true;
        stateSince_ = now;
      } else if (now - stateSince_ >= TILT_REARM_MS) {
        tiltState_ = TILT_READY;
        timerArmed_ = false;
      }
      break;

    case TILT_READY:
      if (fabsf(deg) > TILT_ENTER_DEG) {
        tiltState_ = TILT_ACTIVE;
        curTilt_ = deg;
      }
      break;

    case TILT_ACTIVE:
      if (fabsf(deg) < TILT_EXIT_DEG) {
        tiltState_ = TILT_READY;
        curTilt_ = 0.0f;
      } else {
        curTilt_ = deg;
      }
      break;

    default:
      break;
  }
}

uint32_t GestureEngine::faceDownHeldMs(uint32_t nowMs) const {
  if (faceDownState_ != FD_HELD || !haveSampleMs_) return 0;
  if (nowMs - lastSampleMs_ > MODAL_STALL_MS) return 0;
  return nowMs - faceDownSince_;
}

float GestureEngine::gravityZRatio() const {
  float m = sqrtf(fax_*fax_ + fay_*fay_ + faz_*faz_);
  return (m > 0.05f) ? faz_ / m : 0.0f;
}

TapKind GestureEngine::takeTap() {
  TapKind t = pendingTap_;
  pendingTap_ = TAP_NONE;
  return t;
}
