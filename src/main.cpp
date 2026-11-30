// penbot, stage 1: step-by-step tests. Pick the test with TEST_MODE below.
//
// TEST_MODE 2 - tilt angle, motors off.
//   Wakes the MPU-6050 (ours is an MPU-6500 clone, same registers), takes
//   the pose at start as zero, every 100 ms prints "angle:12.3 filt:11.8".
//   Expected: flat ~0 deg, on its side ~ +90 / -90 deg, changes smoothly.
//
// TEST_MODE 3 - motor without the sensor (sensor not needed).
//   Both driver channels get the same command, so the motor works on
//   either channel. Program, repeated forever:
//     forward 30 % 2 s -> stop 2 s -> backward 30 % 2 s -> stop 2 s,
//     then a slow ramp forward 5, 10, ... 50 %, 1 s each -> stop 2 s.
//   On the ramp note the smallest % where the motor reliably starts:
//   that is MIN_DUTY_PCT for step 4.
//
// TEST_MODE 4 - wiring check with a multimeter (sensor not needed).
//   Driver awake, both channels steady forward 100 % (no PWM), forever.
//   Expected voltages to GND: STBY ~3.3 V, AIN1/BIN1 ~3.3 V, AIN2/BIN2 0 V,
//   VM ~5 V, and between AO1 and AO2 (or BO1 and BO2) ~5 V.

#include <Arduino.h>
#include <Wire.h>
#include "config.h"

// ---------- Settings ----------
const int   TEST_MODE      = 4;     // 2 = angle, 3 = motor test, 4 = wiring check
const bool  INVERT_DIRECTION = false;  // true = swap forward and backward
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

// ---------- Motors ----------
// PWM: analogWrite() on nRF52 uses the hardware PWM, 8 bit (0..255).
// Its default frequency is ~31 kHz (16 MHz, up-down counter to 255), above
// hearing, so the motor doesn't whine and nothing needs to be changed.

// One motor channel of the driver. channel 'A' or 'B',
// signedDutyPct from -100 (full backward) to +100 (full forward), 0 = stop.
// Forward: IN1 = PWM, IN2 = 0. Backward: IN1 = 0, IN2 = PWM. Stop: both 0.
void setMotor(char channel, int signedDutyPct) {
  int in1 = (channel == 'A') ? PIN_AIN1 : PIN_BIN1;
  int in2 = (channel == 'A') ? PIN_AIN2 : PIN_BIN2;

  signedDutyPct = constrain(signedDutyPct, -100, 100);
  if (INVERT_DIRECTION) signedDutyPct = -signedDutyPct;

  int pwm = abs(signedDutyPct) * 255 / 100;  // percent -> 0..255
  if (signedDutyPct > 0) {
    analogWrite(in1, pwm);
    analogWrite(in2, 0);
  } else if (signedDutyPct < 0) {
    analogWrite(in1, 0);
    analogWrite(in2, pwm);
  } else {
    analogWrite(in1, 0);
    analogWrite(in2, 0);
  }
}

// Same command on both channels.
void setBothMotors(int signedDutyPct) {
  setMotor('A', signedDutyPct);
  setMotor('B', signedDutyPct);
}

// Driver asleep and all inputs low.
// Note: once a pin is used by analogWrite(), digitalWrite() no longer
// controls it, so the inputs are set to 0 through analogWrite() as well.
void stopMotors() {
  digitalWrite(PIN_STBY, LOW);
  setBothMotors(0);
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

// ---------- TEST_MODE 3: motor program ----------
struct MotorStep {
  int dutyPct;          // -100..100
  uint32_t durationMs;
};

const MotorStep MOTOR_PROGRAM[] = {
  { 30, 2000}, {0, 2000}, {-30, 2000}, {0, 2000},   // both directions
  {  5, 1000}, {10, 1000}, {15, 1000}, {20, 1000},  // ramp: find MIN_DUTY_PCT
  { 25, 1000}, {30, 1000}, {35, 1000}, {40, 1000},
  { 45, 1000}, {50, 1000}, {0, 2000},
};
const int MOTOR_PROGRAM_LEN = sizeof(MOTOR_PROGRAM) / sizeof(MOTOR_PROGRAM[0]);

void motorTestLoop() {
  static int step = -1;          // -1 = not started yet
  static uint32_t stepStart = 0;
  uint32_t now = millis();

  if (step >= 0 && now - stepStart < MOTOR_PROGRAM[step].durationMs) return;

  // Time for the next step (after the last one start again from the first).
  step = (step + 1) % MOTOR_PROGRAM_LEN;
  stepStart = now;

  int duty = MOTOR_PROGRAM[step].dutyPct;
  setBothMotors(duty);

  Serial.print("motor: ");
  if (duty > 0) Serial.print('+');
  Serial.print(duty);
  Serial.print(" %  ");
  if (duty > 0)      Serial.println("forward");
  else if (duty < 0) Serial.println("backward");
  else               Serial.println("stop");
}

// ---------- TEST_MODE 2: angle ----------
void angleTestLoop() {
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

// ---------- Start ----------
void setup() {
  // First thing, before anything else: driver asleep, inputs low.
  pinMode(PIN_STBY, OUTPUT);
  stopMotors();

  Serial.begin(SERIAL_BAUD);  // no while (!Serial): don't hang without USB
  delay(1500);                // a moment to open the monitor and see the start messages

  if (TEST_MODE == 3) {
    Serial.println("TEST_MODE 3: motor test, sensor not used");
    digitalWrite(PIN_STBY, HIGH);  // wake the driver
  } else if (TEST_MODE == 4) {
    Serial.println("TEST_MODE 4: steady forward 100 %, measure the voltages");
    digitalWrite(PIN_STBY, HIGH);  // wake the driver
    setBothMotors(100);
  } else {
    Wire.begin();               // SDA = D4, SCL = D5 on XIAO
    Wire.setClock(400000);      // fast I2C, 400 kHz
    sensorOk = startSensor();
  }
}

void loop() {
  if (TEST_MODE == 3) {
    motorTestLoop();
  } else if (TEST_MODE == 4) {
    // Nothing to do, outputs stay as set in setup(). Just say we're alive.
    static uint32_t last = 0;
    if (millis() - last >= 2000) {
      last = millis();
      Serial.println("forward 100 %, STBY = 1");
    }
  } else {
    angleTestLoop();
  }
}
