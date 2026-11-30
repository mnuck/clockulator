#ifndef CLOCKULATOR_DIAL_H
#define CLOCKULATOR_DIAL_H

#include <stdint.h>
#include "gesture_engine.h"

// Translates discrete taps and continuous tilt angles into the clock's time
// offset and timezone step requests.
//
// Tilt selects a kitchen-timer gear: shallow (~30 deg) steps minutes, deep
// (~60 deg) steps hours, and the sign chooses forward or back. Entering a gear
// steps immediately and holding accelerates; climbing straight through minutes
// into hours undoes the pass-through minute, downshifting toward level does not
// fire an extra step, and an edge strike undoes any tilt accrued while swinging
// the device onto its side.

enum DialGear {
  GEAR_NONE = 0,
  GEAR_MINUTES = 1,
  GEAR_HOURS = 2,
};

struct DialStepResult {
  int zoneDelta;   // -1 previous zone, 0 unchanged, +1 next zone
};

class DialController {
public:
  void setLogger(ClockLogFn fn) { logFn_ = fn; }

  DialStepResult update(uint32_t nowMs, TapKind tap, float tiltDeg, bool tiltVoided);
  int32_t offsetSeconds() const { return offsetSec_; }
  DialGear activeGear() const { return activeGear_; }

private:
  void logf(const char *fmt, ...) const __attribute__((format(printf, 2, 3)));
  void resetStepper();
  void undoTiltForEdgeTap(uint32_t nowMs);

  ClockLogFn logFn_ = nullptr;

  int32_t offsetSec_ = 0;             // always a whole number of minutes
  DialGear activeGear_ = GEAR_NONE;
  int activeSign_ = 0;
  uint32_t holdStartMs_ = 0;
  uint32_t lastRateMs_ = 0;
  bool haveRateMs_ = false;
  float stepPhase_ = 0.0f;
  bool passThroughMin_ = false;

  uint32_t lastTouchMs_ = 0;
  int32_t gestureStartOffset_ = 0;
  uint32_t lastGestureMs_ = 0;
  bool haveGestureMs_ = false;
};

#endif
