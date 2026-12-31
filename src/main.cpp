// penbot, step 3 of docs/ARCHITECTURE.md: tilt angle and distance grid in
// Serial.
//
// main.cpp only starts things. The work is done by tasks in other files.

#include <Arduino.h>
#include "config.h"
#include "bus/i2c_bus.h"
#include "imu/imu.h"
#include "tof/tof.h"

// Driver asleep, all its inputs low: the motors can't move.
void driverOff() {
  const uint8_t pins[] = {PIN_STBY, PIN_AIN1, PIN_AIN2, PIN_BIN1, PIN_BIN2};
  for (uint8_t pin : pins) {
    digitalWrite(pin, LOW);   // LOW first, so the pin never starts as HIGH
    pinMode(pin, OUTPUT);
    digitalWrite(pin, LOW);
  }
}

void setup() {
  driverOff();                      // always first

  digitalWrite(PIN_SENS_EN, HIGH);  // PCB: switch on the sensor power
  pinMode(PIN_SENS_EN, OUTPUT);
  digitalWrite(PIN_SENS_EN, HIGH);
  delay(100);                       // time for the sensors to start

  Serial.begin(SERIAL_BAUD);        // no while (!Serial): don't hang without USB

  Serial.println("penbot: start, motors off");
  i2cBegin();
  Serial.println("i2c: started");
  imuStart();
  tofStart();
}

void loop() {
  delay(1000);                      // nothing to do here, let the tasks work
}
