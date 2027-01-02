#pragma once

// What the sensors measure. Each sensor task puts its latest data into a
// mailbox: a FreeRTOS queue for one element, where new data replaces old.
// Any task can look into the mailbox without taking the data out.
// The mailboxes are created in main.cpp.
//
// No Arduino.h here: the tests on the PC use this file too.

#include <stdint.h>
#include "config.h"

// Tilt angle, 100 times per second.
struct ImuData {
  uint32_t timeMs;    // millis() when the sensor was read
  float phi;          // degrees, -180..+180, 0 = chassis level
};

// One zone of the grid: the nearest target and the next one behind it.
struct Zone {
  uint16_t d1, d2;    // distance in mm, 0 = no target
  uint16_t s1, s2;    // signal strength in kcps/SPAD: thousands of photons per
                      // second per one cell of the sensor. 65535 = this or more
};

// Distance grid, 15 times per second.
struct TofData {
  uint32_t timeMs;
  Zone zones[TOF_ZONES];    // as the robot sees it, zone 0 is top left
};
