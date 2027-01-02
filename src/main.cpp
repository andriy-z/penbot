// penbot, step 4 of docs/ARCHITECTURE.md: the tilt angle and the distance grid
// go to the PC over Bluetooth and are printed in Serial.
//
// main.cpp only starts things. The work is done by tasks in other files.

#include <Arduino.h>
#include "config.h"
#include "ble/ble.h"
#include "bus/i2c_bus.h"
#include "imu/imu.h"
#include "sensor_data.h"
#include "telemetry/telemetry.h"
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

  bleStart();                       // without Bluetooth the rest still works

  // A mailbox is a queue for one element: it holds only the latest data.
  // Sensors write into the mailboxes, telemetry reads them.
  QueueHandle_t imuMailbox = xQueueCreate(1, sizeof(ImuData));
  QueueHandle_t tofMailbox = xQueueCreate(1, sizeof(TofData));
  imuStart(imuMailbox);
  tofStart(tofMailbox);
  telemetryStart(imuMailbox, tofMailbox);
}

void loop() {
  delay(1000);                      // nothing to do here, let the tasks work
}
