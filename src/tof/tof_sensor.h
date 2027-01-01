#pragma once

// What tof.cpp needs from a distance sensor, whatever its model is.
// The same functions are written twice, in tof_vl53l7cx.cpp and in
// tof_vl53l8cx.cpp. TOF_MODEL in config.h chooses which file is compiled.

#include <Arduino.h>

const int TOF_ZONES   = 64;   // 8x8
const int TOF_TARGETS = 2;    // per zone

// One frame as the sensor gives it: not checked and not turned yet.
// Only the first count[zone] targets are fresh. The rest may hold old numbers
// from previous frames: don't read them.
struct TofFrame {
  uint8_t  count[TOF_ZONES];                 // targets found: 0, 1 or 2
  int16_t  mm[TOF_ZONES][TOF_TARGETS];       // distance
  uint32_t signal[TOF_ZONES][TOF_TARGETS];   // signal strength
  uint8_t  status[TOF_ZONES][TOF_TARGETS];   // 5 and 9 = trusted
};

// All return false on error. The first three also print what went wrong.
bool tofSensorFind();                        // is our model on the bus?
bool tofSensorLoadFirmware();                // 84 KB, a few seconds
bool tofSensorStart(uint8_t hz);             // 8x8 zones, hz frames per second
bool tofSensorIsReady(bool &ready);          // is there a new frame?
bool tofSensorRead(TofFrame &frame);
