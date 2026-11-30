#include "dial.h"

#include <math.h>
#include <stdarg.h>
#include <stdio.h>

static const float TILT_GEAR_SPLIT_DEG = 45.0f;   // below: minutes (~30), above: hours (~60)
static const float TILT_GEAR_HYST_DEG  = 3.0f;    // so a tilt held near the split does not flicker
static const float REPEAT_MIN_HZ       = 2.0f;    // steps/sec on entering a gear
static const float REPEAT_MAX_HZ       = 10.0f;   // steps/sec once fully ramped
static const float REPEAT_ACCEL_S      = 2.5f;    // seconds of holding to reach full speed

static const uint32_t GEAR_PASSTHROUGH_MS = 300;  // undo the single minute step if climbing straight into hours
static const uint32_t GESTURE_END_MS      = 200;  // matches TILT_REARM_MS: level gap before a gesture is over
static const uint32_t IDLE_RESET_MS       = 10000;
static const uint32_t MAX_HOLD_MS         = 30000; // stop advancing if left propped at a tilt

static const int32_t STEP_MINUTE    = 60;
static const int32_t STEP_HOUR      = 3600;
static const int32_t MAX_OFFSET_SEC = 7 * 86400;   // +-7 days covers multi-day & DST lookahead without overflow

void DialController::logf(const char *fmt, ...) const {
  if (!logFn_) return;
  char buf[128];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(buf, sizeof buf, fmt, ap);
  va_end(ap);
  logFn_(buf);
}

void DialController::resetStepper() {
  activeGear_ = GEAR_NONE;
  activeSign_ = 0;
  stepPhase_ = 0.0f;
  passThroughMin_ = false;
}

void DialController::undoTiltForEdgeTap(uint32_t nowMs) {
  if (!haveGestureMs_ || nowMs - lastGestureMs_ > GESTURE_END_MS) return;
  if (offsetSec_ != gestureStartOffset_) {
    logf("tilt: undid %ld min on edge tap",
         (long)(offsetSec_ - gestureStartOffset_) / 60);
  }
  offsetSec_ = gestureStartOffset_;
}

DialStepResult DialController::update(uint32_t nowMs, TapKind tap, float tilt, bool voided) {
  DialStepResult res = { 0 };

  switch (tap) {
    case TAP_DESK:
      offsetSec_ = 0;
      gestureStartOffset_ = 0;
      resetStepper();
      lastTouchMs_ = nowMs;
      logf("tap: desk - back to real time");
      break;
    case TAP_LEFT:
      undoTiltForEdgeTap(nowMs);
      resetStepper();
      lastTouchMs_ = nowMs;
      res.zoneDelta = -1;
      break;
    case TAP_RIGHT:
      undoTiltForEdgeTap(nowMs);
      resetStepper();
      lastTouchMs_ = nowMs;
      res.zoneDelta = +1;
      break;
    case TAP_NONE:
      break;
  }

  float dt = 0.0f;
  if (!haveRateMs_) {
    haveRateMs_ = true;
    lastRateMs_ = nowMs;
  } else if (nowMs != lastRateMs_) {
    dt = (nowMs - lastRateMs_) / 1000.0f;
    lastRateMs_ = nowMs;
  }

  float mag = fabsf(tilt);
  int sign = (tilt > 0.0f) - (tilt < 0.0f);

  DialGear gear = GEAR_NONE;
  if (mag > 0.0f) {
    // Hysteresis: climbing into hours needs a steeper angle than falling back to minutes.
    float split = TILT_GEAR_SPLIT_DEG +
                  (activeGear_ == GEAR_HOURS ? -TILT_GEAR_HYST_DEG : TILT_GEAR_HYST_DEG);
    gear = (mag > split) ? GEAR_HOURS : GEAR_MINUTES;
  }

  bool gearChanged = (gear != activeGear_ || sign != activeSign_);
  if (gearChanged) {
    DialGear prevGear = activeGear_;
    int prevSign = activeSign_;
    uint32_t prevHoldMs = nowMs - holdStartMs_;

    // Climbing straight through the shallow band into hours should move one
    // hour, not 1h 01m: undo the single pass-through minute step.
    if (prevGear == GEAR_MINUTES && gear == GEAR_HOURS && sign == prevSign &&
        passThroughMin_ && prevHoldMs <= GEAR_PASSTHROUGH_MS) {
      offsetSec_ -= prevSign * STEP_MINUTE;
    }

    if (prevGear == GEAR_NONE &&
        (!haveGestureMs_ || nowMs - lastGestureMs_ > GESTURE_END_MS)) {
      gestureStartOffset_ = offsetSec_;
    }

    activeGear_ = gear;
    activeSign_ = sign;
    holdStartMs_ = nowMs;

    // Stepping down from hours to minutes is normally the user returning to
    // level, so do not fire an immediate minute step on downshift.
    bool downshift = (prevGear == GEAR_HOURS && gear == GEAR_MINUTES && sign == prevSign);
    stepPhase_ = (gear != GEAR_NONE && !downshift) ? 1.0f : 0.0f;
    passThroughMin_ = (prevGear == GEAR_NONE && gear == GEAR_MINUTES);

    if (gear != GEAR_NONE) {
      logf("tilt: %s %s (%.0f deg)",
           gear == GEAR_HOURS ? "HOURS" : "minutes",
           sign > 0 ? "forward" : "back", tilt);
    }
  }

  if (activeGear_ != GEAR_NONE || voided) {
    lastGestureMs_ = nowMs;
    haveGestureMs_ = true;
  }

  if (activeGear_ != GEAR_NONE) {
    uint32_t heldMs = nowMs - holdStartMs_;
    if (heldMs <= MAX_HOLD_MS) {
      if (!gearChanged && dt > 0.0f && dt < 0.5f) {
        float ramp = (heldMs / 1000.0f) / REPEAT_ACCEL_S;
        if (ramp > 1.0f) ramp = 1.0f;
        float hz = REPEAT_MIN_HZ + (REPEAT_MAX_HZ - REPEAT_MIN_HZ) * ramp;
        stepPhase_ += hz * dt;
      }
      int32_t unit = (activeGear_ == GEAR_HOURS) ? STEP_HOUR : STEP_MINUTE;
      while (stepPhase_ >= 1.0f) {
        stepPhase_ -= 1.0f;
        int32_t next = offsetSec_ + activeSign_ * unit;
        if (next >  MAX_OFFSET_SEC) next =  MAX_OFFSET_SEC;
        if (next < -MAX_OFFSET_SEC) next = -MAX_OFFSET_SEC;
        offsetSec_ = next;
        if (!gearChanged) passThroughMin_ = false;
      }
      lastTouchMs_ = nowMs;
    } else {
      stepPhase_ = 0.0f;
    }
  }

  if (offsetSec_ != 0 && nowMs - lastTouchMs_ > IDLE_RESET_MS) {
    offsetSec_ = 0;
    gestureStartOffset_ = 0;
  }

  return res;
}
