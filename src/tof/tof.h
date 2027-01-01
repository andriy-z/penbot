#pragma once

#include <Arduino.h>

// Distance sensor: a grid of 8x8 zones, 15 times per second.
// The task sleeps until the sensor says "new frame ready" on the INT wire.

// Call once in setup(), after i2cBegin(). Every new measurement goes to
// eventQueue as an Event.
void tofStart(QueueHandle_t eventQueue);
