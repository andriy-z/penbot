#pragma once

// One I2C bus shared by both sensors. Only one task may talk at a time, so
// every function here takes the mutex (the "key" to the bus), does one
// exchange and gives the mutex back. Other files must not use Wire directly.

#include <Arduino.h>

// Call once in setup(), before the sensor tasks start.
void i2cBegin();

// Write one byte into a register. Returns false if the device didn't answer.
bool i2cWriteReg(uint8_t addr, uint8_t reg, uint8_t value);

// Read count bytes (up to 60), starting from register reg.
bool i2cReadRegs(uint8_t addr, uint8_t reg, uint8_t *buf, uint8_t count);

// For the distance sensor: 2-byte register numbers and any size. Long data
// goes in pieces, and the bus is free for other tasks between them.
bool i2cWriteBig(uint8_t addr, uint16_t reg, const uint8_t *data, uint32_t size);
bool i2cReadBig(uint8_t addr, uint16_t reg, uint8_t *buf, uint32_t size);
