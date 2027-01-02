#pragma once

// The frame that the robot sends to the PC. Its format is described in
// docs/PROTOCOL.md: change both together.
//
// Only packing, no Bluetooth and no Arduino.h: this is tested on the PC
// (pio test -e native).

#include <stdint.h>
#include "sensor_data.h"

const uint8_t PROTOCOL_VERSION = 1;

// Bits of Frame::flags. The others need motors and commands: not used yet.
const uint8_t FLAG_IMU_OK = 1 << 0;
const uint8_t FLAG_TOF_OK = 1 << 1;

// Everything that goes into one frame, in normal units.
struct RobotState {
  uint16_t seq;         // frame counter
  uint32_t timeMs;      // when the distance grid was read
  bool imuOk;           // false = imu holds no valid data
  bool tofOk;           // false = tof holds no valid data
  ImuData imu;
  TofData tof;
  uint16_t batteryMv;   // 0 = not measured
  int8_t rssi;          // dBm, 0 = unknown
};

// The bytes as they go over Bluetooth. Numbers are little-endian, the same as
// in the memory of nRF52840 and of a PC, so the struct is sent as it is.
struct Frame {
  uint8_t  version;
  uint8_t  flags;
  uint16_t seq;
  uint32_t timeMs;
  int16_t  phi;             // 1/100 of a degree
  uint16_t batteryMv;
  int8_t   rssi;
  uint8_t  reserved[3];
  uint8_t  zones[64][3];    // two 12-bit distances per zone
  uint8_t  signal[32];      // two zones per byte, 2 bits per target
};
static_assert(sizeof(Frame) == 240, "Frame must be 240 bytes, see PROTOCOL.md");

void packFrame(const RobotState &state, Frame &frame);
