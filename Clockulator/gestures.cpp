#include "gestures.h"
#include <Wire.h>
#include <math.h>
#include "SensorQMI8658.hpp"

#define I2C_SDA 47
#define I2C_SCL 48

// ---------------------------------------------------------------------------
// Tuning. Measured on this board, not taken from a datasheet.
//
// Thresholds are multiples of the measured resting gravity. See gestures.h for
// why absolute g values are not trustworthy on this part.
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
static const uint32_t ACCEL_STARTUP_MS = 250;   // sensor output settling after enable

// az/|a| needed to take the current orientation as level. Resting reads about
// 0.95. The wait for an upright device and the capture itself share this: when
// the wait accepted less than the capture, a device left in between retried a
// blocking capture for ever.
static const float UPRIGHT_MIN = 0.70f;
static const float ACCEL_EMA = 0.15f;   // ~100ms smoothing at ~370Hz polling

// Calibration and tilt-control lifecycle. Kept as one explicit state machine
// rather than separate booleans so handling suppression, desk-tap settling, and
// modal resets cannot leave stale sub-flags armed.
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

static SensorQMI8658 QMI;
static bool ready = false;

static float gx0 = 0, gy0 = 0, gz0 = 1, gMag = 1.0f;   // resting gravity
static float neutralAngle = 0.0f;
static float fax = 0, fay = 0, faz = 1;                // smoothed
static bool reseedEma = false;

static TiltState tiltState = TILT_UNCALIBRATED;
static uint32_t stateSince = 0;
static bool timerArmed = false;
static bool relearnAfterSettle = false;
static float curTilt = 0.0f;

static FaceDownState faceDownState = FD_UP;
static uint32_t faceDownSince = 0;

static TapKind pendingTap = TAP_NONE;
static uint32_t lastTapMs = 0;
static bool haveTapMs = false;

bool gesturesReady() { return ready; }
float tiltDeg() { return curTilt; }
bool tiltVoided() { return tiltState == TILT_VOIDED; }

static void enterVoided() {
  if (tiltState != TILT_VOIDED) Serial.println("tilt: void until level");
  tiltState = TILT_VOIDED;
  timerArmed = false;
  curTilt = 0.0f;
}

// Average gravity while the device sits still, and take that as level. Also
// records |g|, which every threshold is scaled against. All checks are
// dimensionless ratios so they stay immune to the QMI8658's range quirk.
// Rejects non-upright or moving captures so boot handling, face-down boot, or
// picking the device up right after a desk tap cannot corrupt neutral or |g|.
static bool captureNeutral() {
  float sx = 0, sy = 0, sz = 0, sm = 0;
  float minM = 1e9f, maxM = 0.0f;
  int n = 0;
  uint32_t start = millis();
  while (millis() - start < 400) {
    float ax, ay, az;
    if (QMI.getDataReady() && QMI.getAccelerometer(ax, ay, az)) {
      float m = sqrtf(ax*ax + ay*ay + az*az);
      sx += ax; sy += ay; sz += az; sm += m;
      if (m < minM) minM = m;
      if (m > maxM) maxM = m;
      n++;
    }
  }
  if (n < 10 || sm <= 0.0f) {
    Serial.printf("gestures: level not learned, n=%d\n", n);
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
    Serial.printf("gestures: level not learned, upright %.2f steady %.3f spread %.2f\n",
                  upright, steady, spread);
    return false;
  }
  gx0 = ax0; gy0 = ay0; gz0 = az0;
  gMag = m;
  neutralAngle = atan2f(gx0, gz0);
  fax = gx0; fay = gy0; faz = gz0;
  reseedEma = false;
  tiltState = TILT_READY;
  timerArmed = false;
  curTilt = 0.0f;
  return true;
}

bool gesturesBegin() {
  Wire.begin(I2C_SDA, I2C_SCL);

  // A cold power-up regularly leaves the QMI8658 not yet answering, and a short
  // retry burst is not always enough -- observed failing all of 5 x 200ms, which
  // leaves the device with no gestures at all until it is power-cycled again.
  for (int attempt = 1; attempt <= 12 && !ready; attempt++) {
    ready = QMI.begin(Wire, QMI8658_L_SLAVE_ADDRESS, I2C_SDA, I2C_SCL);
    if (!ready) {
      Serial.printf("gestures: QMI8658 attempt %d failed\n", attempt);
      delay(250);
      Wire.end();
      delay(50);
      Wire.begin(I2C_SDA, I2C_SCL);   // re-init the bus, not just the driver
    }
  }
  if (!ready) return false;

  // Widest range, for headroom on the 7-9g edge strikes. The configured range
  // is not reliably honoured, which is why nothing downstream trusts its scale.
  // Pass selfTest=false explicitly: SensorLib defaults it to true, which sets
  // CTRL2.aST while the accelerometer is disabled right before enabling it.
  QMI.configAccelerometer(SensorQMI8658::ACC_RANGE_16G, SensorQMI8658::ACC_ODR_1000Hz,
                          SensorQMI8658::LPF_MODE_0, true, false);
  QMI.enableAccelerometer();

  // The output swings wildly for about 100 ms after enabling: measured up to
  // 7.8 times gravity with the board at rest, and steady to 0.3% by 150 ms.
  // Averaged in, it skews level and |g|, and captureNeutral() rejects it.
  delay(ACCEL_STARTUP_MS);
  captureNeutral();
  return true;
}

// Follow an impact briefly and classify it by its dominant axis. Blocks for
// TAP_FOLLOW_MS, which is imperceptible and only happens on a real strike.
static TapKind classifyImpact(float ax, float ay, float az, float amag) {
  float bx = ax, by = ay, bz = az, best = amag;
  uint32_t start = millis();
  while (millis() - start < TAP_FOLLOW_MS) {
    float x, y, z;
    if (QMI.getDataReady() && QMI.getAccelerometer(x, y, z)) {
      float m = sqrtf(x*x + y*y + z*z);
      if (m > best) { best = m; bx = x; by = y; bz = z; }
    }
  }
  (void)by;

  float dx = (bx - gx0) / gMag;
  float dz = (bz - gz0) / gMag;

  if (fabsf(dx) > fabsf(dz)) return (dx < 0) ? TAP_LEFT : TAP_RIGHT;
  return TAP_DESK;
}

void gesturesPoll() {
  if (!ready || !QMI.getDataReady()) return;

  float ax, ay, az;
  if (!QMI.getAccelerometer(ax, ay, az)) return;

  uint32_t now = millis();
  float amag = sqrtf(ax*ax + ay*ay + az*az);

  // --- tap ---------------------------------------------------------------
  if (tiltState != TILT_UNCALIBRATED &&
      amag > TAP_TRIGGER_REL * gMag &&
      (!haveTapMs || now - lastTapMs > TAP_REFRACTORY_MS)) {
    TapKind kind = classifyImpact(ax, ay, az, amag);
    lastTapMs = millis();
    haveTapMs = true;
    pendingTap = kind;
    // A flat desk tap means the device is sitting where it belongs, so re-learn
    // level once the impact settles. Tilt reads zero until then, so the reset
    // to real time is not undone by decaying pre-tap tilt or by the case still
    // ringing. The filter keeps running, so both are gone when settling ends.
    // An edge strike happens in the hand, so void tilt (which also cancels any
    // pending desk-tap re-learn).
    if (kind == TAP_DESK) {
      tiltState = TILT_SETTLING;
      relearnAfterSettle = true;
      stateSince = lastTapMs;
      timerArmed = false;
      curTilt = 0.0f;
    } else {
      relearnAfterSettle = false;
      enterVoided();
    }
    return;
  }

  // --- filter & face-down ------------------------------------------------
  if (reseedEma) {
    fax = ax; fay = ay; faz = az;
    reseedEma = false;
  } else {
    fax += (ax - fax) * ACCEL_EMA;
    fay += (ay - fay) * ACCEL_EMA;
    faz += (az - faz) * ACCEL_EMA;
  }

  float m = sqrtf(fax*fax + fay*fay + faz*faz);
  bool down = (m > 0.05f) && (faz / m < -0.5f);
  if (!down) {
    faceDownState = FD_UP;
  } else if (faceDownState == FD_UP) {
    faceDownState = FD_HELD;
    faceDownSince = now;
  }

  // --- tilt state machine ------------------------------------------------
  if (tiltState == TILT_UNCALIBRATED) {
    if (m > 0.05f && faz / m >= UPRIGHT_MIN) {
      if (!timerArmed) {
        timerArmed = true;
        stateSince = now;
      } else if (now - stateSince >= NEUTRAL_SETTLE_MS) {
        timerArmed = false;
        captureNeutral();
      }
    } else {
      timerArmed = false;
    }
    return;
  }

  if (tiltState == TILT_SETTLING) {
    if (now - stateSince < NEUTRAL_SETTLE_MS) return;
    if (relearnAfterSettle) {
      relearnAfterSettle = false;
      // Do not retry a rejected capture: the device has probably been picked up,
      // and a later one could take a hand-held tilt as level. Settle once more,
      // since the filter did not run during the capture.
      if (!captureNeutral()) {
        tiltState = TILT_SETTLING;
        stateSince = millis();
      }
      return;
    }
    tiltState = TILT_READY;
  }

  // Pitching toward vertical in the Y-Z plane shrinks the X-Z projection into
  // noise, making atan2f(fax, faz) swing wildly. Treat steep Y-Z pitch (<50% of
  // gravity in X-Z, ~60 deg) the same as going past vertical in X-Z: void tilt
  // until held near level again, so mid-swing hand rotation cannot clear void
  // state before an edge tap.
  float xzMag = hypotf(fax, faz);
  bool outOfPlane = (m <= 0.05f || xzMag / m < 0.5f);
  float deg = 0.0f;
  if (!outOfPlane) {
    float a = atan2f(fax, faz) - neutralAngle;
    while (a >  (float)M_PI) a -= 2.0f * (float)M_PI;
    while (a < -(float)M_PI) a += 2.0f * (float)M_PI;
    deg = TILT_SIGN * a * 180.0f / (float)M_PI;
  }

  if (outOfPlane || fabsf(deg) > 90.0f) {
    enterVoided();
    return;
  }

  switch (tiltState) {
    case TILT_VOIDED:
      if (fabsf(deg) >= TILT_EXIT_DEG) {
        timerArmed = false;
      } else if (!timerArmed) {
        timerArmed = true;
        stateSince = now;
      } else if (now - stateSince >= TILT_REARM_MS) {
        tiltState = TILT_READY;
        timerArmed = false;
      }
      break;

    case TILT_READY:
      if (fabsf(deg) > TILT_ENTER_DEG) {
        tiltState = TILT_ACTIVE;
        curTilt = deg;
      }
      break;

    case TILT_ACTIVE:
      if (fabsf(deg) < TILT_EXIT_DEG) {
        tiltState = TILT_READY;
        curTilt = 0.0f;
      } else {
        curTilt = deg;
      }
      break;

    default:
      break;
  }
}

uint32_t faceDownHeldMs() {
  return (faceDownState == FD_HELD) ? (millis() - faceDownSince) : 0;
}

void gesturesResetFaceDown() {
  faceDownState = FD_LATCHED;
  reseedEma = true;
  pendingTap = TAP_NONE;
  curTilt = 0.0f;
  timerArmed = false;
  relearnAfterSettle = false;
  if (tiltState != TILT_UNCALIBRATED) {
    tiltState = TILT_VOIDED;
  }
}

float gravityZRatio() {
  float m = sqrtf(fax*fax + fay*fay + faz*faz);
  return (m > 0.05f) ? faz / m : 0.0f;
}

bool screenFacingDown() {
  if (!ready) return false;
  float sz = 0, mag = 0;
  int n = 0;
  uint32_t start = millis();
  while (millis() - start < 250) {
    float ax, ay, az;
    if (QMI.getDataReady() && QMI.getAccelerometer(ax, ay, az)) {
      sz += az;
      mag += sqrtf(ax*ax + ay*ay + az*az);
      n++;
    }
  }
  if (!n || mag <= 0) return false;
  float ratio = (sz / n) / (mag / n);
  Serial.printf("orientation: az/|a| = %+.2f (face-down below -0.50), n=%d\n", ratio, n);
  return ratio < -0.5f;   // gravity pointing out through the screen
}

TapKind takeTap() {
  TapKind t = pendingTap;
  pendingTap = TAP_NONE;
  return t;
}
