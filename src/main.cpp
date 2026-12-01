// penbot: motor speed and direction from the tilt angle.
//
//   sensor (accelerometer) -> angle -> filter -> % of motor power -> driver
//
// Flat: motor stands still. Tilt one way: forward, other way: backward.
// The bigger the tilt, the faster. Full speed from MAX_ANGLE_DEG.
//
// Older step-by-step tests (I2C scanner, motor test, wiring check) are in
// the git history.

#include <Arduino.h>
#include <Wire.h>
#include "config.h"

// ---------- Settings ----------
const float DEAD_ZONE_DEG    = 3;     // below this angle the motor stands still
const float MAX_ANGLE_DEG    = 45;    // at this angle and above: full speed
const int   MIN_DUTY_PCT     = 25;    // smallest % where the motor reliably starts
const int   MAX_DUTY_PCT     = 100;   // full speed
const float FILTER_ALPHA     = 0.2;   // 0..1, smaller = smoother but slower
const bool  INVERT_DIRECTION = false; // true = swap forward and backward
const uint32_t LOOP_PERIOD_MS = 10;   // read the sensor 100 times per second

// ---------- State ----------
float angleOffset = 0;   // angle of the pose at start, it becomes zero
float angleFilt   = 0;   // filtered angle

// ================= Motor =================

// PWM is made by the nRF52840 hardware PWM peripheral. The chip has 4 PWM
// modules (HwPWM0..HwPWM3), each with 4 channels, and any pin can be
// connected to any channel. We take module HwPWM0 for the motor.
//
// Frequency: the module counts 0 -> PWM_MAX, then starts again from 0
//   (up mode, set by the core) at 16 MHz, so
//   f = 16 MHz / 255 = ~63 kHz, above hearing: the motor doesn't whine.
// Duty: the output is 1 while the counter is below the written value,
//   so value 0 = always 0, PWM_MAX = always 1.
// More bits = finer steps but lower frequency (10 bits: ~15.6 kHz, audible).
const int PWM_BITS = 8;
const int PWM_MAX  = (1 << PWM_BITS) - 1;  // counter top: 2^8 - 1 = 255

void motorInit() {
  HwPWM0.addPin(PIN_AIN1);    // connect the pins to channels of the module
  HwPWM0.addPin(PIN_AIN2);    // (addPin also sets them to output 0)
  HwPWM0.setResolution(PWM_BITS);  // counter counts 0 -> PWM_MAX
  HwPWM0.setClockDiv(PWM_PRESCALER_PRESCALER_DIV_1);  // 16 MHz, no divider
  HwPWM0.begin();             // start the module
}

// Motor on driver channel A (outputs AO1/AO2). duty from -100 (full
// backward) to +100 (full forward), 0 = stop.
// Forward: AIN1 = PWM, AIN2 = 0. Backward: AIN1 = 0, AIN2 = PWM.
// Channel B is not used: its inputs are held low by the driver itself.
void setMotor(int duty) {
  if (INVERT_DIRECTION) duty = -duty;
  int pwm = abs(duty) * PWM_MAX / 100;  // percent -> 0..255

  if (duty > 0) {
    HwPWM0.writePin(PIN_AIN1, pwm);
    HwPWM0.writePin(PIN_AIN2, 0);
  } else {
    HwPWM0.writePin(PIN_AIN1, 0);
    HwPWM0.writePin(PIN_AIN2, pwm);  // duty = 0 gives pwm = 0: both inputs low, stop
  }
}

// ================= Sensor =================

// Write one byte into a sensor register.
void mpuWrite(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(value);
  Wire.endTransmission();
}

// Wake the sensor and configure it.
void mpuInit() {
  Wire.begin();                 // SDA = D4, SCL = D5 on XIAO
  Wire.setClock(400000);        // fast I2C, 400 kHz
  mpuWrite(0x6B, 0x00);         // PWR_MGMT_1: wake up (it sleeps after power-on)
  mpuWrite(0x1A, 0x03);         // CONFIG: built-in low-pass filter ~44 Hz
  mpuWrite(0x1C, 0x00);         // ACCEL_CONFIG: range +-2 g (16384 = 1 g)
  delay(50);                    // time for the first measurements
}

// Read the accelerometer: ax, ay, az. Returns false if the sensor didn't answer.
bool mpuReadAccel(int16_t &ax, int16_t &ay, int16_t &az) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);             // ACCEL_XOUT_H: first of 6 bytes
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU_ADDR, 6) != 6) return false;
  // Each value is two bytes, high byte first. Read them into an array
  // first: in "(read() << 8) | read()" C++ may call the two reads in any order.
  uint8_t b[6];
  for (int i = 0; i < 6; i++) b[i] = Wire.read();
  ax = (b[0] << 8) | b[1];
  ay = (b[2] << 8) | b[3];
  az = (b[4] << 8) | b[5];
  return true;
}

// ================= Angle =================

// Tilt around the sensor Y axis, from where gravity points (in the X-Z
// plane). Result -180..+180 deg. On our mounting the tilt turns the sensor
// around Y: ax and az change, ay stays near 0. (Around X it would be
// atan2(ay, az), but with ay ~ 0 that angle jumps by 180 deg when az
// crosses zero.)
float computeAngle(int16_t ax, int16_t ay, int16_t az) {
  return atan2(ax, az) * 180.0 / PI;
}

// Keep an angle inside -180..+180. -336 and +24 are the same pose.
float wrapAngle(float deg) {
  while (deg > 180)   deg -= 360;
  while (deg <= -180) deg += 360;
  return deg;
}

// The sensor must lie still: average ~1 s of readings, that pose becomes zero.
// Raw values are averaged, not angles: near 180 deg the angles +179 and
// -179 would average to a wrong 0.
void calibrateZero() {
  long sumX = 0, sumY = 0, sumZ = 0;
  for (int i = 0; i < 100; i++) {
    int16_t ax, ay, az;
    if (mpuReadAccel(ax, ay, az)) {
      sumX += ax;
      sumY += ay;
      sumZ += az;
    }
    delay(10);
  }
  angleOffset = computeAngle(sumX / 100, sumY / 100, sumZ / 100);
}

// ================= Angle -> motor =================

// Angle -> motor % (-100..100), sign = direction.
//   |angle| < DEAD_ZONE_DEG          -> 0 (ignore noise near zero)
//   DEAD_ZONE_DEG .. MAX_ANGLE_DEG   -> straight line MIN_DUTY .. MAX_DUTY
//   |angle| >= MAX_ANGLE_DEG         -> MAX_DUTY
// Starts from MIN_DUTY, not 0: below it the geared motor only hums.
int angleToDuty(float angle) {
  float a = fabs(angle);
  int duty;
  if (a < DEAD_ZONE_DEG) {
    duty = 0;
  } else if (a >= MAX_ANGLE_DEG) {
    duty = MAX_DUTY_PCT;
  } else {
    float part = (a - DEAD_ZONE_DEG) / (MAX_ANGLE_DEG - DEAD_ZONE_DEG);  // 0..1
    duty = MIN_DUTY_PCT + (int)(part * (MAX_DUTY_PCT - MIN_DUTY_PCT));
  }
  return (angle < 0) ? -duty : duty;
}

// ================= Main =================

void setup() {
  // First thing: driver asleep, inputs low, so the motor never twitches.
  pinMode(PIN_STBY, OUTPUT);
  digitalWrite(PIN_STBY, LOW);
  motorInit();
  setMotor(0);

  Serial.begin(SERIAL_BAUD);    // no while (!Serial): don't hang without USB

  mpuInit();
  calibrateZero();

  digitalWrite(PIN_STBY, HIGH); // sensor ready: wake the driver
}

void loop() {
  static uint32_t lastLoop = 0;
  static int count = 0;

  if (millis() - lastLoop < LOOP_PERIOD_MS) return;
  lastLoop = millis();

  // 1. Read the sensor. No answer (e.g. a wire fell off): stop the motor.
  int16_t ax, ay, az;
  if (!mpuReadAccel(ax, ay, az)) {
    setMotor(0);
    Serial.println("sensor error");
    return;
  }

  // 2. Angle relative to the start pose.
  float angle = wrapAngle(computeAngle(ax, ay, az) - angleOffset);

  // 3. Filter: move a bit (FILTER_ALPHA) towards the new value each time,
  //    so motor vibration doesn't shake the speed. The step is wrapped too,
  //    so +179 -> -179 is a 2 deg step, not 358.
  angleFilt = wrapAngle(angleFilt + FILTER_ALPHA * wrapAngle(angle - angleFilt));

  // 4. Angle -> motor.
  int duty = angleToDuty(angleFilt);
  setMotor(duty);

  // 5. Print every 10th time (10 lines per second).
  if (++count >= 10) {
    count = 0;
    Serial.print("ax:");
    Serial.print(ax);
    Serial.print(" ay:");
    Serial.print(ay);
    Serial.print(" az:");
    Serial.print(az);
    Serial.print(" angle:");
    Serial.print(angle, 1);
    Serial.print(" filt:");
    Serial.print(angleFilt, 1);
    Serial.print(" duty:");
    Serial.println(duty);
  }
}
