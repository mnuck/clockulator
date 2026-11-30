#include "gestures.h"

#include <Arduino.h>
#include <Wire.h>
#include "SensorQMI8658.hpp"

#define I2C_SDA 47
#define I2C_SCL 48

static const uint32_t ACCEL_STARTUP_MS = 250;   // sensor output settling after enable

static SensorQMI8658 QMI;
static GestureEngine engine;
static bool ready = false;

static void serialLog(const char *line) {
  Serial.println(line);
}

static uint32_t hwNowMs(void *) {
  return millis();
}

static bool hwReadAccel(float *ax, float *ay, float *az, void *) {
  return QMI.getDataReady() && QMI.getAccelerometer(*ax, *ay, *az);
}

static const ImuSampleSource HW_SRC = { nullptr, hwNowMs, hwReadAccel };

bool gesturesReady() { return ready; }
float tiltDeg() { return engine.tiltDeg(); }
bool tiltVoided() { return engine.tiltVoided(); }
uint32_t faceDownHeldMs() { return engine.faceDownHeldMs(millis()); }
void gesturesResetFaceDown() { engine.resetFaceDown(); }
float gravityZRatio() { return engine.gravityZRatio(); }
TapKind takeTap() { return engine.takeTap(); }

bool screenFacingDown() {
  if (!ready) return false;
  return engine.measureScreenFacingDown(HW_SRC);
}

bool gesturesBegin() {
  engine.setLogger(serialLog);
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
  engine.captureNeutral(HW_SRC);
  return true;
}

void gesturesPoll() {
  if (!ready) return;
  float ax, ay, az;
  if (!hwReadAccel(&ax, &ay, &az, nullptr)) return;
  engine.pollSample(millis(), ax, ay, az, HW_SRC);
}
