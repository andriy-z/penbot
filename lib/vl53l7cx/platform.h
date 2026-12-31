#pragma once

// Settings of the ST driver and the functions it needs from us.
// The functions are in src/tof/tof_platform.cpp: they use our shared I2C bus.
// The other files in this folder are the ST driver, taken unchanged from the
// "Adafruit VL53L7CX" 1.0.0 library.

#include <stdint.h>
#include <string.h>

typedef struct {
  uint16_t address;   // 7-bit I2C address
} VL53L7CX_Platform;

// Two targets in every zone, see zones in docs/PROTOCOL.md.
#define VL53L7CX_NB_TARGET_PER_ZONE 2U

// Results we don't use. Without them a frame is ~1 KB, about 25 ms on I2C.
#define VL53L7CX_DISABLE_AMBIENT_PER_SPAD
#define VL53L7CX_DISABLE_NB_SPADS_ENABLED
#define VL53L7CX_DISABLE_RANGE_SIGMA_MM
#define VL53L7CX_DISABLE_REFLECTANCE_PERCENT
#define VL53L7CX_DISABLE_MOTION_INDICATOR

// All return 0 = OK, 1 = error.
uint8_t RdByte(VL53L7CX_Platform *p, uint16_t reg, uint8_t *value);
uint8_t WrByte(VL53L7CX_Platform *p, uint16_t reg, uint8_t value);
uint8_t RdMulti(VL53L7CX_Platform *p, uint16_t reg, uint8_t *values, uint32_t size);
uint8_t WrMulti(VL53L7CX_Platform *p, uint16_t reg, uint8_t *values, uint32_t size);
void SwapBuffer(uint8_t *buffer, uint16_t size);
uint8_t WaitMs(VL53L7CX_Platform *p, uint32_t ms);
