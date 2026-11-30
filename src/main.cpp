// penbot: firmware skeleton.
// For now: safe start (motors off) and a check that the board flashes and
// prints to Serial. Stage 1 (motor speed from tilt) is written step by step
// following docs/SPEC.md.

#include <Arduino.h>
#include "config.h"

void setup() {
  // First thing: driver asleep, all inputs low. This way the motors don't
  // twitch while the rest of the firmware is still starting.
  pinMode(PIN_STBY, OUTPUT);
  digitalWrite(PIN_STBY, LOW);
  pinMode(PIN_AIN1, OUTPUT); digitalWrite(PIN_AIN1, LOW);
  pinMode(PIN_AIN2, OUTPUT); digitalWrite(PIN_AIN2, LOW);
  pinMode(PIN_BIN1, OUTPUT); digitalWrite(PIN_BIN1, LOW);
  pinMode(PIN_BIN2, OUTPUT); digitalWrite(PIN_BIN2, LOW);

  // No while (!Serial): without USB the firmware would hang here.
  Serial.begin(SERIAL_BAUD);
}

void loop() {
  static uint32_t last = 0;
  if (millis() - last >= 1000) {
    last = millis();
    Serial.println("penbot: alive, motors off");
  }
}
