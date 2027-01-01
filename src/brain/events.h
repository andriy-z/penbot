#pragma once

// Messages for brain. Sensor tasks put them into one queue, brain takes them
// out one by one. Sensors know nothing about brain or about each other.
// The queue is created in main.cpp and given to every task that needs it.

#include <Arduino.h>
#include "config.h"

// New tilt angle, 100 times per second.
struct ImuEvent {
  uint32_t timeMs;    // millis() when the sensor was read
  float phi;          // degrees, -180..+180, 0 = chassis level
};

// One zone of the grid: the nearest target and the next one behind it.
struct Zone {
  uint16_t d1, d2;    // distance in mm, 0 = no target
  uint16_t s1, s2;    // signal strength, 65535 = this or more
};

// New distance grid, 15 times per second.
struct TofEvent {
  uint32_t timeMs;
  Zone zones[TOF_ZONES];    // as the robot sees it, zone 0 is top left
};

enum EventType { EVENT_IMU, EVENT_TOF };

// What lies in the queue. type says which field to read: imu or tof.
// They share the same memory (union), because only one is used at a time.
struct Event {
  EventType type;
  union {
    ImuEvent imu;
    TofEvent tof;
  };
};
