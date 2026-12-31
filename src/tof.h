#pragma once

// Distance sensor (VL53L7CX): a grid of 8x8 zones, 15 times per second.
// The task sleeps until the sensor says "new frame ready" on the INT wire.

// Call once in setup(), after i2cBegin().
void tofStart();
