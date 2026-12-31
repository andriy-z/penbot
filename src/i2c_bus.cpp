#include "i2c_bus.h"

#include <Wire.h>
#include "config.h"

static SemaphoreHandle_t busMutex;

void i2cBegin() {
  busMutex = xSemaphoreCreateMutex();
  Wire.begin();
  Wire.setClock(I2C_CLOCK_HZ);
}

// When nobody talks, both lines are held high by resistors. A low line means
// no sensor power or a short circuit. Wire would wait forever on such a bus,
// so check before every exchange.
static bool busIsIdle() {
  for (int i = 0; i < 10; i++) {
    if (digitalRead(PIN_SDA) && digitalRead(PIN_SCL)) return true;
    delayMicroseconds(5);   // the lines may still be rising
  }
  return false;
}

bool i2cWriteReg(uint8_t addr, uint8_t reg, uint8_t value) {
  xSemaphoreTake(busMutex, portMAX_DELAY);
  bool ok = busIsIdle();
  if (ok) {
    Wire.beginTransmission(addr);
    Wire.write(reg);
    Wire.write(value);
    ok = (Wire.endTransmission() == 0);
  }
  xSemaphoreGive(busMutex);
  return ok;
}

bool i2cReadRegs(uint8_t addr, uint8_t reg, uint8_t *buf, uint8_t count) {
  xSemaphoreTake(busMutex, portMAX_DELAY);
  bool ok = busIsIdle();
  if (ok) {
    Wire.beginTransmission(addr);
    Wire.write(reg);
    ok = (Wire.endTransmission() == 0);
  }
  if (ok) {
    ok = (Wire.requestFrom(addr, count) == count);
  }
  if (ok) {
    for (int i = 0; i < count; i++) buf[i] = Wire.read();
  }
  xSemaphoreGive(busMutex);
  return ok;
}
