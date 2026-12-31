// Connects the ST driver (lib/vl53l7cx) to our shared I2C bus.

#include <Arduino.h>
#include <platform.h>
#include "i2c_bus.h"

uint8_t RdMulti(VL53L7CX_Platform *p, uint16_t reg, uint8_t *values, uint32_t size) {
  return i2cReadBig(p->address, reg, values, size) ? 0 : 1;
}

uint8_t WrMulti(VL53L7CX_Platform *p, uint16_t reg, uint8_t *values, uint32_t size) {
  return i2cWriteBig(p->address, reg, values, size) ? 0 : 1;
}

uint8_t RdByte(VL53L7CX_Platform *p, uint16_t reg, uint8_t *value) {
  return RdMulti(p, reg, value, 1);
}

uint8_t WrByte(VL53L7CX_Platform *p, uint16_t reg, uint8_t value) {
  return WrMulti(p, reg, &value, 1);
}

// The sensor sends numbers high byte first, our chip keeps them low byte
// first: reverse every group of 4 bytes.
void SwapBuffer(uint8_t *buffer, uint16_t size) {
  for (int i = 0; i + 3 < size; i += 4) {
    uint8_t b0 = buffer[i];
    uint8_t b1 = buffer[i + 1];
    buffer[i]     = buffer[i + 3];
    buffer[i + 1] = buffer[i + 2];
    buffer[i + 2] = b1;
    buffer[i + 3] = b0;
  }
}

uint8_t WaitMs(VL53L7CX_Platform *, uint32_t ms) {
  delay(ms);   // other tasks work meanwhile
  return 0;
}
