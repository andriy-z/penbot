// penbot, stage 1, step 1: I2C scanner.
// Every 2 s: list all devices on the I2C bus and read MPU-6050 WHO_AM_I.
// Expected: a device at 0x68 and WHO_AM_I = 0x68.
// Motors stay off the whole time.

#include <Arduino.h>
#include <Wire.h>
#include "config.h"

const uint8_t MPU_REG_WHO_AM_I = 0x75;  // register that holds the chip ID

// Safe start: driver asleep, all inputs low, so the motors never twitch.
void motorsOff() {
  pinMode(PIN_STBY, OUTPUT); digitalWrite(PIN_STBY, LOW);
  pinMode(PIN_AIN1, OUTPUT); digitalWrite(PIN_AIN1, LOW);
  pinMode(PIN_AIN2, OUTPUT); digitalWrite(PIN_AIN2, LOW);
  pinMode(PIN_BIN1, OUTPUT); digitalWrite(PIN_BIN1, LOW);
  pinMode(PIN_BIN2, OUTPUT); digitalWrite(PIN_BIN2, LOW);
}

// Try every address 1..126. A device that answers returns 0 from
// endTransmission(). Returns how many devices were found.
int scanBus() {
  int found = 0;
  for (uint8_t addr = 1; addr < 127; addr++) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() == 0) {
      Serial.print("  found device at 0x");
      if (addr < 0x10) Serial.print('0');
      Serial.println(addr, HEX);
      found++;
    }
  }
  return found;
}

// Read one register of the MPU-6050. Returns -1 if the chip didn't answer.
int readMpuRegister(uint8_t reg) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return -1;  // false = keep the bus for the read
  if (Wire.requestFrom(MPU_ADDR, 1) != 1) return -1;
  return Wire.read();
}

void setup() {
  motorsOff();
  Serial.begin(SERIAL_BAUD);  // no while (!Serial): don't hang without USB
  Wire.begin();               // SDA = D4, SCL = D5 on XIAO
}

void loop() {
  Serial.println("I2C scan...");
  int found = scanBus();
  if (found == 0) {
    Serial.println("  nothing found: check SDA/SCL wires, VCC and GND of the GY-521");
  }

  int who = readMpuRegister(MPU_REG_WHO_AM_I);
  if (who < 0) {
    Serial.println("MPU-6050: no answer at 0x68");
  } else {
    Serial.print("MPU-6050 WHO_AM_I = 0x");
    Serial.print(who, HEX);
    // Genuine MPU-6050 answers 0x68; clones often answer something else
    // (0x70, 0x72, 0x98) but usually work the same.
    Serial.println(who == 0x68 ? "  OK" : "  (not 0x68: clone, e.g. 0x70 = MPU-6500)");
  }

  Serial.println();
  delay(2000);
}
