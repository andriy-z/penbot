// penbot, stage 1, step 2: tilt angle from the accelerometer, motors off.
//
// What it does:
//   1. Wakes the MPU-6050 (our module is an MPU-6500 clone, same registers).
//   2. For ~1 s averages the angle while the sensor lies still: that pose
//      becomes zero.
//   3. Every 10 ms reads the accelerometer and computes the tilt angle phi.
//   4. Every 100 ms prints the raw and the filtered angle in Serial Plotter
//      format: "angle:12.3 filt:11.8".
// Expected: lying flat ~0 deg, on its side ~ +90 / -90 deg, changes smoothly.

#include <Arduino.h>
#include <Wire.h>
#include "config.h"

// ---------- Settings ----------
const char  TILT_AXIS      = 'X';   // tilt around sensor X ('X') or Y ('Y')
const float FILTER_ALPHA   = 0.2;   // 0..1, smaller = smoother but slower
const uint32_t LOOP_PERIOD_MS  = 10;   // 100 Hz
const uint32_t PRINT_PERIOD_MS = 100;  // 10 lines per second
const int   CALIB_SAMPLES  = 100;   // 100 x 10 ms = ~1 s for zero calibration
const int   MAX_I2C_ERRORS = 5;     // after this many failed reads in a row: re-init

// ---------- MPU-6050 registers ----------
const uint8_t REG_CONFIG       = 0x1A;  // built-in low-pass filter
const uint8_t REG_ACCEL_CONFIG = 0x1C;  // accelerometer range
const uint8_t REG_ACCEL_XOUT_H = 0x3B;  // first of 6 bytes: ax, ay, az
const uint8_t REG_PWR_MGMT_1   = 0x6B;  // sleep / wake
const uint8_t REG_WHO_AM_I     = 0x75;  // chip ID

// ---------- State ----------
float angleOffset = 0;   // angle of the "zero" pose, measured at start
float angleFilt   = 0;   // filtered angle
int   i2cErrors   = 0;   // failed reads in a row
bool  sensorOk    = false;

// Safe start: driver asleep, all inputs low, so the motors never twitch.
void stopMotors() {
  pinMode(PIN_STBY, OUTPUT); digitalWrite(PIN_STBY, LOW);
  pinMode(PIN_AIN1, OUTPUT); digitalWrite(PIN_AIN1, LOW);
  pinMode(PIN_AIN2, OUTPUT); digitalWrite(PIN_AIN2, LOW);
  pinMode(PIN_BIN1, OUTPUT); digitalWrite(PIN_BIN1, LOW);
  pinMode(PIN_BIN2, OUTPUT); digitalWrite(PIN_BIN2, LOW);
}

// Write one byte into a sensor register. Returns true on success.
bool mpuWrite(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

// Read one byte from a sensor register. Returns -1 if the chip didn't answer.
int mpuReadByte(uint8_t reg) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return -1;  // false = keep the bus for the read
  if (Wire.requestFrom(MPU_ADDR, 1) != 1) return -1;
  return Wire.read();
}

// Wake the sensor and configure it. Returns true if it answered.
bool mpuInit() {
  int who = mpuReadByte(REG_WHO_AM_I);
  if (who < 0) {
    Serial.println("MPU: no answer at 0x68");
    return false;
  }
  if (who != 0x68) {
    // Clones answer differently (ours: 0x70 = MPU-6500). Only a warning.
    Serial.print("MPU: WHO_AM_I = 0x");
    Serial.print(who, HEX);
    Serial.println(" (clone, continuing)");
  }
  bool ok = mpuWrite(REG_PWR_MGMT_1, 0x00)     // wake up (it sleeps after power-on)
         && mpuWrite(REG_CONFIG, 0x03)         // built-in filter ~44 Hz
         && mpuWrite(REG_ACCEL_CONFIG, 0x00);  // range +-2 g
  delay(50);  // give the sensor time to produce the first samples
  return ok;
}

// Read ax, ay, az (raw numbers, 16384 = 1 g). Returns true on success.
bool mpuReadAccel(int16_t &ax, int16_t &ay, int16_t &az) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(REG_ACCEL_XOUT_H);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU_ADDR, 6) != 6) return false;
  // Each value is two bytes, high byte first.
  ax = (Wire.read() << 8) | Wire.read();
  ay = (Wire.read() << 8) | Wire.read();
  az = (Wire.read() << 8) | Wire.read();
  return true;
}

// Tilt angle in degrees from the direction of gravity.
// Around X: how much gravity moved from Z towards Y, and so on.
float computeAngle(int16_t ax, int16_t ay, int16_t az) {
  float radians;
  if (TILT_AXIS == 'X') radians = atan2(ay, az);
  else                  radians = atan2(ax, az);
  return radians * 180.0 / PI;
}

// Keep an angle inside -180..+180 deg. Example: -336 is the same as +24.
float wrapAngle(float deg) {
  while (deg > 180)   deg -= 360;
  while (deg <= -180) deg += 360;
  return deg;
}

// Sensor must lie still: for ~1 s average the raw accelerometer values and
// use the angle of that average as zero. (Averaging the raw values, not the
// angles, works in any pose: angles near 180 would average +179 and -179
// into a wrong 0.) Returns false if reading failed.
bool calibrateZero() {
  Serial.println("Calibrating zero, keep the sensor still...");
  long sumX = 0, sumY = 0, sumZ = 0;
  for (int i = 0; i < CALIB_SAMPLES; i++) {
    int16_t ax, ay, az;
    if (!mpuReadAccel(ax, ay, az)) return false;
    sumX += ax; sumY += ay; sumZ += az;
    delay(LOOP_PERIOD_MS);
  }
  angleOffset = computeAngle(sumX / CALIB_SAMPLES, sumY / CALIB_SAMPLES, sumZ / CALIB_SAMPLES);
  angleFilt = 0;
  Serial.print("Zero offset = ");
  Serial.print(angleOffset, 1);
  Serial.print(" deg (raw ax ay az = ");
  Serial.print(sumX / CALIB_SAMPLES); Serial.print(' ');
  Serial.print(sumY / CALIB_SAMPLES); Serial.print(' ');
  Serial.print(sumZ / CALIB_SAMPLES);
  Serial.println(")");
  return true;
}

// Init + calibration together. Used at start and after I2C errors.
bool startSensor() {
  return mpuInit() && calibrateZero();
}

void setup() {
  stopMotors();               // first thing, before anything else
  Serial.begin(SERIAL_BAUD);  // no while (!Serial): don't hang without USB
  delay(1500);                // a moment to open the monitor and see the start messages
  Wire.begin();               // SDA = D4, SCL = D5 on XIAO
  Wire.setClock(400000);      // fast I2C, 400 kHz
  sensorOk = startSensor();
}

void loop() {
  static uint32_t lastLoop = 0;
  static uint32_t lastPrint = 0;
  static uint32_t lastRetry = 0;
  static float angle = 0;

  uint32_t now = millis();

  // Sensor lost: motors stay off, try again once per second.
  if (!sensorOk) {
    if (now - lastRetry >= 1000) {
      lastRetry = now;
      Serial.println("Sensor error, retrying...");
      sensorOk = startSensor();
      i2cErrors = 0;
    }
    return;
  }

  if (now - lastLoop < LOOP_PERIOD_MS) return;
  lastLoop = now;

  int16_t ax, ay, az;
  if (!mpuReadAccel(ax, ay, az)) {
    i2cErrors++;
    if (i2cErrors >= MAX_I2C_ERRORS) {
      stopMotors();
      Serial.println("ERROR: I2C read failed 5 times in a row");
      sensorOk = false;
    }
    return;
  }
  i2cErrors = 0;

  angle = wrapAngle(computeAngle(ax, ay, az) - angleOffset);
  // Simple low-pass filter: move the filtered value a bit towards the new one.
  // The difference is wrapped too, so going from +179 to -179 counts as a
  // 2 deg step, not 358.
  angleFilt = wrapAngle(angleFilt + FILTER_ALPHA * wrapAngle(angle - angleFilt));

  if (now - lastPrint >= PRINT_PERIOD_MS) {
    lastPrint = now;
    Serial.print("angle:");
    Serial.print(angle, 1);
    Serial.print(" filt:");
    Serial.println(angleFilt, 1);
  }
}
