// Connects the ST driver (lib/vl53l7cx or lib/vl53l8cx) to our shared I2C bus.

#include <Arduino.h>
#include "config.h"
#include "bus/i2c_bus.h"

#if TOF_MODEL == 7
#include <platform.h>
typedef VL53L7CX_Platform Platform;
#else
#include <vl53l8cx_platform.h>
typedef VL53L8CX_Platform Platform;
#endif

uint8_t RdMulti(Platform *p, uint16_t reg, uint8_t *values, uint32_t size) {
  return i2cReadBig(p->address, reg, values, size) ? 0 : 1;
}

uint8_t WrMulti(Platform *p, uint16_t reg, uint8_t *values, uint32_t size) {
  return i2cWriteBig(p->address, reg, values, size) ? 0 : 1;
}

uint8_t RdByte(Platform *p, uint16_t reg, uint8_t *value) {
  return RdMulti(p, reg, value, 1);
}

uint8_t WrByte(Platform *p, uint16_t reg, uint8_t value) {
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

uint8_t WaitMs(Platform *, uint32_t ms) {
  delay(ms);   // other tasks work meanwhile
  return 0;
}
