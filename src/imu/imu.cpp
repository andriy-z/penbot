#include "imu.h"

#include <Arduino.h>
#include "config.h"
#include "bus/i2c_bus.h"

// Sensor registers. They are the same in MPU-6050 and MPU-6500.
const uint8_t REG_SMPLRT_DIV   = 0x19;
const uint8_t REG_CONFIG       = 0x1A;
const uint8_t REG_GYRO_CONFIG  = 0x1B;
const uint8_t REG_ACCEL_CONFIG = 0x1C;
const uint8_t REG_ACCEL_CONFIG2 = 0x1D;   // only in MPU-6500
const uint8_t REG_INT_PIN_CFG  = 0x37;
const uint8_t REG_INT_ENABLE   = 0x38;
const uint8_t REG_ACCEL_XOUT_H = 0x3B;    // first of 14 data bytes
const uint8_t REG_PWR_MGMT_1   = 0x6B;
const uint8_t REG_WHO_AM_I     = 0x75;
const uint8_t WHO_MPU6500      = 0x70;

const float ACCEL_LSB_PER_G   = 16384;    // range +-2 g
const float GYRO_LSB_PER_DPS  = 65.5;     // range +-500 degrees per second

// Angle filter: 98% gyroscope (fast, but drifts slowly), 2% accelerometer
// (no drift, but shaken by every push).
const float GYRO_WEIGHT  = 0.98;
const float ACCEL_WEIGHT = 0.02;          // together they must give 1

const uint32_t INT_TIMEOUT_MS = 50;       // normally INT comes every 10 ms
const int      MAX_BAD_READS  = 5;        // in a row, ~50 ms: sensor is lost
const uint32_t RETRY_MS       = 1000;     // pause if a restart didn't help
const int      PRINT_EVERY    = 50;       // 100 samples/s -> 2 lines/s

// A gyroscope shows a small rotation even when it lies still (the bias).
// We measure it once after power-on and then subtract it.
const int   BIAS_SAMPLES       = 100;
const float BIAS_MAX_SPREAD    = 2;       // more than this, dps = it was moved

struct ImuSample {
  float ax, ay, az;   // g
  float gy;           // rotation around the Y axis, degrees per second
};

static TaskHandle_t imuTaskHandle;

// Runs on every INT pulse. I2C is too slow for an interrupt handler, so it
// only wakes the task.
static void onImuInt() {
  BaseType_t taskWoken = pdFALSE;
  vTaskNotifyGiveFromISR(imuTaskHandle, &taskWoken);
  portYIELD_FROM_ISR(taskWoken);          // switch to the task right away
}

// The address differs between the breadboard and the PCB: try both.
// Returns 0 if nobody answered.
static uint8_t findSensor(uint8_t &who) {
  if (i2cReadRegs(MPU_ADDR_HIGH, REG_WHO_AM_I, &who, 1)) return MPU_ADDR_HIGH;
  if (i2cReadRegs(MPU_ADDR_LOW, REG_WHO_AM_I, &who, 1)) return MPU_ADDR_LOW;
  return 0;
}

static bool setupSensor(uint8_t addr, uint8_t who) {
  if (!i2cWriteReg(addr, REG_PWR_MGMT_1, 0x80)) return false;  // reset
  delay(100);
  if (!i2cWriteReg(addr, REG_PWR_MGMT_1, 0x01)) return false;  // wake up
  delay(50);

  bool ok = true;
  ok &= i2cWriteReg(addr, REG_CONFIG, 0x03);        // low-pass filter ~40 Hz
  ok &= i2cWriteReg(addr, REG_SMPLRT_DIV, 9);       // 1000 / (1 + 9) = 100 Hz
  ok &= i2cWriteReg(addr, REG_GYRO_CONFIG, 0x08);   // +-500 dps
  ok &= i2cWriteReg(addr, REG_ACCEL_CONFIG, 0x00);  // +-2 g
  if (who == WHO_MPU6500) {
    // MPU-6500 has a separate low-pass filter for the accelerometer.
    ok &= i2cWriteReg(addr, REG_ACCEL_CONFIG2, 0x03);
  }
  ok &= i2cWriteReg(addr, REG_INT_PIN_CFG, 0x00);   // INT: short high pulse
  ok &= i2cWriteReg(addr, REG_INT_ENABLE, 0x01);    // pulse on new data
  return ok;
}

// Two bytes, high byte first -> signed number.
static int16_t toInt16(const uint8_t *b) {
  return (int16_t)((b[0] << 8) | b[1]);
}

static bool readSample(uint8_t addr, ImuSample &s) {
  // 14 bytes: accel X, Y, Z, temperature, gyro X, Y, Z
  uint8_t b[14];
  if (!i2cReadRegs(addr, REG_ACCEL_XOUT_H, b, 14)) return false;
  s.ax = toInt16(&b[0]) / ACCEL_LSB_PER_G;
  s.ay = toInt16(&b[2]) / ACCEL_LSB_PER_G;
  s.az = toInt16(&b[4]) / ACCEL_LSB_PER_G;
  s.gy = toInt16(&b[10]) / GYRO_LSB_PER_DPS;
  return true;
}

// Keep an angle inside -180..+180: -336 and +24 are the same pose.
static float wrapAngle(float deg) {
  while (deg > 180)   deg -= 360;
  while (deg <= -180) deg += 360;
  return deg;
}

// No INT pulse: find out what is broken, the INT wire or the whole sensor.
static void checkAndPrintNoInt(uint8_t addr) {
  uint8_t who;
  if (i2cReadRegs(addr, REG_WHO_AM_I, &who, 1)) {
    Serial.println("imu error: sensor answers, but no INT pulses. Check the INT wire (D7)");
  } else {
    Serial.println("imu error: sensor doesn't answer on I2C");
  }
}

// Sleep until the sensor reports new data on INT, then read it.
// One failed read is not a problem: wait for the next sample.
// Returns false (and prints why) if the sensor is lost.
static bool waitForSample(uint8_t addr, ImuSample &s) {
  for (int i = 0; i < MAX_BAD_READS; i++) {
    bool gotInt = ulTaskNotifyTake(pdTRUE, ms2tick(INT_TIMEOUT_MS)) > 0;
    if (!gotInt) {
      checkAndPrintNoInt(addr);
      return false;
    }
    if (readSample(addr, s)) return true;
  }
  Serial.println("imu error: INT works, but reading fails");
  return false;
}

// Measure the gyroscope bias: the average of 100 samples without movement.
// If the robot was moved, try again, as long as needed.
// Returns false only after a sensor error.
static bool calibrateGyro(uint8_t addr, float &bias) {
  Serial.println("imu: calibrating, don't move the robot");
  ulTaskNotifyTake(pdTRUE, 0);            // forget old INT pulses

  while (true) {
    float sum = 0;
    float minGy = 1000, maxGy = -1000;    // outside the sensor range
    for (int i = 0; i < BIAS_SAMPLES; i++) {
      ImuSample s;
      if (!waitForSample(addr, s)) return false;
      sum += s.gy;
      minGy = min(minGy, s.gy);
      maxGy = max(maxGy, s.gy);
    }

    if (maxGy - minGy < BIAS_MAX_SPREAD) {
      bias = sum / BIAS_SAMPLES;
      Serial.print("imu: calibrated, gyro bias = ");
      Serial.println(bias, 2);
      return true;
    }
    Serial.println("imu: the robot was moved, calibrating again");
  }
}

// Angle around the sensor Y axis, from the direction of gravity.
static float accelAngle(const ImuSample &s) {
  float deg = atan2f(s.ax, s.az) * 180.0f / PI;
  return IMU_ANGLE_SIGN * wrapAngle(deg - IMU_ZERO_DEG);
}

// Complementary filter: old angle + new sample -> new angle.
// dt = seconds since the last sample.
static float updateAngle(float phi, const ImuSample &s, float bias, float dt) {
  // Gyroscope: old angle + rotation. Minus, because the gyroscope shows a
  // negative rotation when accelAngle() grows.
  float rate = IMU_ANGLE_SIGN * -(s.gy - bias);
  float gyroPhi = phi + rate * dt;

  // Accelerometer: angle from gravity.
  float accelPhi = accelAngle(s);

  // Only for a robot standing upside down, near +-180. There the angles can
  // be 179 and -179: almost the same pose, but the average is 0. Write the
  // second one as 181, then the average is right.
  if (accelPhi - gyroPhi > 180)  accelPhi -= 360;
  if (accelPhi - gyroPhi < -180) accelPhi += 360;

  phi = GYRO_WEIGHT * gyroPhi + ACCEL_WEIGHT * accelPhi;
  return wrapAngle(phi);                  // 181 -> -179
}

// Print every 50th sample. Only for step 2: later the angle goes to brain.
static void printSometimes(const ImuSample &s, float phi) {
  static int count = 0;
  static uint32_t lastPrintMs = 0;

  count++;
  if (count < PRINT_EVERY) return;
  count = 0;

  uint32_t nowMs = millis();
  uint32_t passedMs = max(nowMs - lastPrintMs, (uint32_t)1);
  lastPrintMs = nowMs;

  Serial.print("phi:");
  Serial.print(phi, 1);
  Serial.print(" accel:");
  Serial.print(accelAngle(s), 1);
  Serial.print(" ax:");
  Serial.print(s.ax, 2);
  Serial.print(" ay:");
  Serial.print(s.ay, 2);
  Serial.print(" az:");
  Serial.print(s.az, 2);
  Serial.print(" hz:");
  Serial.println(PRINT_EVERY * 1000 / passedMs);
}

// Main loop of the sensor. Returns only when the sensor is lost:
// true = it worked before that, false = not a single sample came.
static bool runSensor(uint8_t addr, float bias) {
  ImuSample s;

  ulTaskNotifyTake(pdTRUE, 0);            // forget old INT pulses

  // First sample: only the accelerometer knows the start angle.
  if (!waitForSample(addr, s)) return false;
  float phi = accelAngle(s);
  Serial.print("imu: INT and data OK, start angle = ");
  Serial.println(phi, 1);
  uint32_t lastUs = micros();

  while (waitForSample(addr, s)) {
    uint32_t nowUs = micros();
    float dt = (nowUs - lastUs) / 1000000.0f;
    lastUs = nowUs;

    phi = updateAngle(phi, s, bias, dt);
    printSometimes(s, phi);
  }
  return true;
}

static void imuTask(void *) {
  // Pull-down: with a broken wire the pin stays low and doesn't catch noise.
  pinMode(PIN_MPU_INT, INPUT_PULLDOWN);
  attachInterrupt(PIN_MPU_INT, onImuInt, RISING);

  // Kept after a sensor error: then the robot may be moving, and a new
  // calibration would be impossible.
  float bias = 0;
  bool calibrated = false;

  while (true) {
    uint8_t who = 0;
    uint8_t addr = findSensor(who);
    if (addr == 0) {
      Serial.println("imu error: sensor not found. Check sensor power, GND and wires");
    } else if (!setupSensor(addr, who)) {
      Serial.println("imu error: setup failed");
    } else {
      Serial.print("imu: sensor found and set up, address 0x");
      Serial.print(addr, HEX);
      Serial.print(", WHO_AM_I = 0x");
      Serial.println(who, HEX);

      if (!calibrated) calibrated = calibrateGyro(addr, bias);
      if (calibrated) {
        bool worked = runSensor(addr, bias);
        if (worked) {                     // just lost: restart it right away
          Serial.println("imu: sensor lost, restarting it");
          continue;
        }
      }
    }
    delay(RETRY_MS);                      // restart didn't help: wait a bit
  }
}

void imuStart() {
  // Stack 512 words = 2 KB. Priority is above loop(), below Bluetooth.
  xTaskCreate(imuTask, "imu", 512, NULL, TASK_PRIO_NORMAL, &imuTaskHandle);
}
