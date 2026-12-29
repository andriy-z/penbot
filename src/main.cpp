// penbot, step 1 of docs/ARCHITECTURE.md: I2C scanner.
//
// Every 2 seconds: look for devices on the I2C bus, print what was found.
// Expected on the breadboard: 0x29 (distance sensor) and 0x69 (tilt sensor).

#include <Arduino.h>
#include <Wire.h>
#include "config.h"

const uint32_t SCAN_PERIOD_MS = 2000;

// Driver asleep, all its inputs low: the motors can't move.
void driverOff() {
  const uint8_t pins[] = {PIN_STBY, PIN_AIN1, PIN_AIN2, PIN_BIN1, PIN_BIN2};
  for (uint8_t pin : pins) {
    digitalWrite(pin, LOW);   // LOW first, so the pin never starts as HIGH
    pinMode(pin, OUTPUT);
    digitalWrite(pin, LOW);
  }
}

// When nobody talks, resistors on the sensor modules hold both I2C lines
// high. A low line means no sensor power, or a short circuit. Wire would
// hang on such a bus, so check before using it.
bool busIsIdle() {
  pinMode(PIN_SDA, INPUT);
  pinMode(PIN_SCL, INPUT);
  delay(1);
  bool sda = digitalRead(PIN_SDA);
  bool scl = digitalRead(PIN_SCL);
  if (sda && scl) return true;

  Serial.print("I2C bus error: SDA=");
  Serial.print(sda);
  Serial.print(" SCL=");
  Serial.print(scl);
  Serial.println(", both must be 1. Check sensor power, GND and wires");
  return false;
}

// Read one byte from the device. The register number is sent first;
// it is 1 byte long in the tilt sensor and 2 bytes in the distance sensor.
// Returns -1 if the device didn't answer.
int readReg(uint8_t addr, uint16_t reg, int regBytes) {
  Wire.beginTransmission(addr);
  if (regBytes == 2) Wire.write((uint8_t)(reg >> 8));
  Wire.write((uint8_t)(reg & 0xFF));
  if (Wire.endTransmission() != 0) return -1;
  if (Wire.requestFrom(addr, (uint8_t)1) != 1) return -1;
  return Wire.read();
}

void printHex(int value) {
  if (value < 0) {
    Serial.print("no answer");
    return;
  }
  Serial.print("0x");
  if (value < 0x10) Serial.print("0");
  Serial.print(value, HEX);
}

// Tilt sensor: register 0x75 (WHO_AM_I) holds the chip type.
void printMpuInfo(uint8_t addr) {
  Serial.print("  tilt sensor, WHO_AM_I = ");
  printHex(readReg(addr, 0x75, 1));   // 0x68 = MPU-6050, 0x70 = MPU-6500
  Serial.println();
}

// Distance sensor: chip type in registers 0 and 1 of memory page 0.
// Register 0x7FFF selects the page; page 2 is the normal one.
void selectTofPage(uint8_t page) {
  Wire.beginTransmission(TOF_ADDR);
  Wire.write((uint8_t)0x7F);
  Wire.write((uint8_t)0xFF);
  Wire.write(page);
  Wire.endTransmission();
}

void printTofInfo() {
  selectTofPage(0);
  int device   = readReg(TOF_ADDR, 0x0000, 2);
  int revision = readReg(TOF_ADDR, 0x0001, 2);
  selectTofPage(2);

  Serial.print("  distance sensor, device = ");
  printHex(device);                   // 0xF0 expected
  Serial.print(", revision = ");
  printHex(revision);                 // 0x02 = VL53L7CX, 0x0C = VL53L8CX
  Serial.println();
}

void scanBus() {
  bool tofFound = false;
  bool mpuFound = false;

  // Addresses below 0x08 and above 0x77 are reserved by the I2C standard.
  for (uint8_t addr = 0x08; addr <= 0x77; addr++) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() != 0) continue;   // nobody answered

    Serial.print("found ");
    printHex(addr);
    Serial.println();

    if (addr == TOF_ADDR) {
      tofFound = true;
      printTofInfo();
    } else if (addr == MPU_ADDR_LOW || addr == MPU_ADDR_HIGH) {
      mpuFound = true;
      printMpuInfo(addr);
    }
  }

  Serial.print("result: distance sensor ");
  Serial.print(tofFound ? "OK" : "MISSING");
  Serial.print(", tilt sensor ");
  Serial.println(mpuFound ? "OK" : "MISSING");
}

void setup() {
  driverOff();                      // always first

  digitalWrite(PIN_SENS_EN, HIGH);  // PCB: switch on the sensor power
  pinMode(PIN_SENS_EN, OUTPUT);
  digitalWrite(PIN_SENS_EN, HIGH);
  delay(100);                       // time for the sensors to start

  Serial.begin(SERIAL_BAUD);        // no while (!Serial): don't hang without USB
}

void loop() {
  Serial.println("--- I2C scan ---");
  if (busIsIdle()) {
    Wire.begin();
    Wire.setClock(I2C_CLOCK_HZ);
    scanBus();
    Wire.end();                     // free the pins for the next busIsIdle()
  }
  delay(SCAN_PERIOD_MS);
}
