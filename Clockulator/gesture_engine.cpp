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
//
// Noise alone would allow a low entry (rest under 0.5 deg, handling under 4),
// and this started at 9/4. In use that was too sensitive: picking the device up
// or glancing at it off-axis produces real 10-20 deg tilts, each costing a
// minute. 20 sits clear of that and still well under the ~30 deg minutes
// gesture; exiting at 12 lets it stop when brought back roughly level.
static const float TILT_ENTER_DEG = 20.0f;
static const float TILT_EXIT_DEG  = 12.0f;

// Once void (see TiltState), tilt comes back only after this long near level.
// An edge strike swings the filter through level for a sample or two, which
// must not count.
static const uint32_t TILT_REARM_MS = 200;

// Tap, normalised by resting gravity. On the bench a deliberate strike measured
// 7-9 and handling noise stayed under 1.9, which put this at 3.5. Days of actual
// use showed that was too high -- real taps are softer than test taps. Lowered
// to 2.5, which keeps roughly 1.3x margin over handling noise; if picking the
// device up ever causes a phantom reset, this is the reason.
static const float TAP_TRIGGER_REL = 2.5f;
static const uint32_t TAP_REFRACTORY_MS = 400;
static const uint32_t TAP_FOLLOW_MS = 60;   // track the impact to find its true peak

// Direction, from the impulse vector minus gravity:
//   left edge  -> X about -8.8    right edge -> X about +8.4
//   flat desk  -> Z about +7.4    (X near zero)
// So the dominant axis names the gesture and the sign of X names the side.

static const uint32_t NEUTRAL_SETTLE_MS = 600;
static const uint32_t NEUTRAL_CAPTURE_MS = 400;
static const uint32_t FACEDOWN_BOOT_MS = 250;

// az/|a| needed to take the current orientation as level. Resting reads about
// 0.95. The wait for an upright device and the capture itself share this: when
// the wait accepted less than the capture, a device left in between retried a
// blocking capture for ever.
static const float UPRIGHT_MIN = 0.70f;
static const float ACCEL_EMA = 0.15f;   // ~100ms smoothing at ~370Hz polling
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

// Average gravity while the device sits still, and take that as level. Also
// records |g|, which every threshold is scaled against. All checks are
// dimensionless ratios so they stay immune to the QMI8658's range quirk.
// Rejects non-upright or moving captures so boot handling, face-down boot, or
// picking the device up right after a desk tap cannot corrupt neutral or |g|.
bool GestureEngine::captureNeutral(const ImuSampleSource &src) {
  float sx = 0, sy = 0, sz = 0, sm = 0;
  float minM = 1e9f, maxM = 0.0f;
  int n = 0;
  uint32_t start = src.nowMs(src.ctx);
  while (src.nowMs(src.ctx) - start < NEUTRAL_CAPTURE_MS) {
    float ax, ay, az;
    if (src.readAccel(&ax, &ay, &az, src.ctx)) {
      float m = sqrtf(ax*ax + ay*ay + az*az);
      sx += ax; sy += ay; sz += az; sm += m;
      if (m < minM) minM = m;
      if (m > maxM) maxM = m;
      n++;
    }
  }
  if (n < 10 || sm <= 0.0f) {
    logf("gestures: level not learned, n=%d", n);
    return false;
  }
  float ax0 = sx / n, ay0 = sy / n, az0 = sz / n;
  float meanM = sm / n;
  float m = sqrtf(ax0*ax0 + ay0*ay0 + az0*az0);
  if (m <= 0.05f) return false;
  float upright = az0 / m;                   // must be upright (~45 deg)
  float steady  = m / meanM;                 // falls if rotated during capture
  float spread  = (maxM - minM) / meanM;     // rises if moving or vibrating
  // The last two limits are not from a calibration capture. Log what was
  // measured on a rejection, so they can be retuned from the device.
  if (upright < UPRIGHT_MIN || steady < 0.97f || spread > 0.25f) {
    logf("gestures: level not learned, upright %.2f steady %.3f spread %.2f",
         upright, steady, spread);
    return false;
  }
  gx0_ = ax0; gy0_ = ay0; gz0_ = az0;
  gMag_ = m;
  neutralAngle_ = atan2f(gx0_, gz0_);
  fax_ = gx0_; fay_ = gy0_; faz_ = gz0_;
  reseedEma_ = false;
  tiltState_ = TILT_READY;
  timerArmed_ = false;
  curTilt_ = 0.0f;
  return true;
}

// Follow an impact briefly and classify it by its dominant axis.
TapKind GestureEngine::classifyImpact(float ax, float ay, float az, float amag,
                                      const ImuSampleSource &src) {
  float bx = ax, by = ay, bz = az, best = amag;
  uint32_t start = src.nowMs(src.ctx);
  while (src.nowMs(src.ctx) - start < TAP_FOLLOW_MS) {
    float x, y, z;
    if (src.readAccel(&x, &y, &z, src.ctx)) {
      float m = sqrtf(x*x + y*y + z*z);
      if (m > best) { best = m; bx = x; by = y; bz = z; }
    }
  }
  (void)by;

  float dx = (bx - gx0_) / gMag_;
  float dz = (bz - gz0_) / gMag_;

  if (fabsf(dx) > fabsf(dz)) return (dx < 0) ? TAP_LEFT : TAP_RIGHT;
  return TAP_DESK;
}

void GestureEngine::pollSample(uint32_t now, float ax, float ay, float az,
                               const ImuSampleSource &src) {
  float amag = sqrtf(ax*ax + ay*ay + az*az);

  // --- tap ---------------------------------------------------------------
  if (tiltState_ != TILT_UNCALIBRATED &&
      amag > TAP_TRIGGER_REL * gMag_ &&
      (!haveTapMs_ || now - lastTapMs_ > TAP_REFRACTORY_MS)) {
    TapKind kind = classifyImpact(ax, ay, az, amag, src);
    lastTapMs_ = src.nowMs(src.ctx);
    haveTapMs_ = true;
    pendingTap_ = kind;
    // A flat desk tap means the device is sitting where it belongs, so re-learn
    // level once the impact settles. Tilt reads zero until then, so the reset
    // to real time is not undone by decaying pre-tap tilt or by the case still
    // ringing. The filter keeps running, so both are gone when settling ends.
    // An edge strike happens in the hand, so void tilt (which also cancels any
    // pending desk-tap re-learn).
    if (kind == TAP_DESK) {
      tiltState_ = TILT_SETTLING;
      relearnAfterSettle_ = true;
      stateSince_ = lastTapMs_;
      timerArmed_ = false;
      curTilt_ = 0.0f;
    } else {
      relearnAfterSettle_ = false;
      enterVoided();
    }
    return;
  }

  // --- filter & face-down ------------------------------------------------
  if (reseedEma_) {
    fax_ = ax; fay_ = ay; faz_ = az;
    reseedEma_ = false;
  } else {
    fax_ += (ax - fax_) * ACCEL_EMA;
    fay_ += (ay - fay_) * ACCEL_EMA;
    faz_ += (az - faz_) * ACCEL_EMA;
  }

  float m = sqrtf(fax_*fax_ + fay_*fay_ + faz_*faz_);
  bool down = (m > 0.05f) && (faz_ / m < -0.5f);
  if (!down) {
    faceDownState_ = FD_UP;
  } else if (faceDownState_ == FD_UP) {
    faceDownState_ = FD_HELD;
    faceDownSince_ = now;
  }

  // --- tilt state machine ------------------------------------------------
  if (tiltState_ == TILT_UNCALIBRATED) {
    if (m > 0.05f && faz_ / m >= UPRIGHT_MIN) {
      if (!timerArmed_) {
        timerArmed_ = true;
        stateSince_ = now;
      } else if (now - stateSince_ >= NEUTRAL_SETTLE_MS) {
        timerArmed_ = false;
        captureNeutral(src);
      }
    } else {
      timerArmed_ = false;
    }
    return;
  }

  if (tiltState_ == TILT_SETTLING) {
    if (now - stateSince_ < NEUTRAL_SETTLE_MS) return;
    if (relearnAfterSettle_) {
      relearnAfterSettle_ = false;
      // Do not retry a rejected capture: the device has probably been picked up,
      // and a later one could take a hand-held tilt as level. Settle once more,
      // since the filter did not run during the capture.
      if (!captureNeutral(src)) {
        tiltState_ = TILT_SETTLING;
        stateSince_ = src.nowMs(src.ctx);
      }
      return;
    }
    tiltState_ = TILT_READY;
  }

  // Pitching toward vertical in the Y-Z plane shrinks the X-Z projection into
  // noise, making atan2f(fax, faz) swing wildly. Treat steep Y-Z pitch (<50% of
  // gravity in X-Z, ~60 deg) the same as going past vertical in X-Z: void tilt
  // until held near level again, so mid-swing hand rotation cannot clear void
  // state before an edge tap.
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

void GestureEngine::resetFaceDown() {
  faceDownState_ = FD_LATCHED;
  reseedEma_ = true;
  pendingTap_ = TAP_NONE;
  curTilt_ = 0.0f;
  timerArmed_ = false;
  relearnAfterSettle_ = false;
  if (tiltState_ != TILT_UNCALIBRATED) {
    tiltState_ = TILT_VOIDED;
  }
}

float GestureEngine::gravityZRatio() const {
  float m = sqrtf(fax_*fax_ + fay_*fay_ + faz_*faz_);
  return (m > 0.05f) ? faz_ / m : 0.0f;
}

bool GestureEngine::measureScreenFacingDown(const ImuSampleSource &src) {
  float sz = 0, mag = 0;
  int n = 0;
  uint32_t start = src.nowMs(src.ctx);
  while (src.nowMs(src.ctx) - start < FACEDOWN_BOOT_MS) {
    float ax, ay, az;
    if (src.readAccel(&ax, &ay, &az, src.ctx)) {
      sz += az;
      mag += sqrtf(ax*ax + ay*ay + az*az);
      n++;
    }
  }
  if (!n || mag <= 0.0f) return false;
  float ratio = (sz / n) / (mag / n);
  logf("orientation: az/|a| = %+.2f (face-down below -0.50), n=%d", ratio, n);
  return ratio < -0.5f;   // gravity pointing out through the screen
}

TapKind GestureEngine::takeTap() {
  TapKind t = pendingTap_;
  pendingTap_ = TAP_NONE;
  return t;
}
