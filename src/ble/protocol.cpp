#include "protocol.h"

#include <math.h>
#include <string.h>

const uint16_t MAX_DISTANCE = 4095;   // the biggest number in 12 bits

static uint16_t limitDistance(uint16_t mm) {
  return mm > MAX_DISTANCE ? MAX_DISTANCE : mm;
}

// 0 = no target, 1 = low, 2 = medium, 3 = high.
static uint8_t signalLevel(uint16_t mm, uint16_t signal) {
  if (mm == 0) return 0;
  if (signal >= SIGNAL_HIGH) return 3;
  if (signal >= SIGNAL_MEDIUM) return 2;
  return 1;
}

// Two distances of 12 bits = 24 bits = 3 bytes.
static void packDistances(const Zone &zone, uint8_t *bytes) {
  uint16_t d1 = limitDistance(zone.d1);
  uint16_t d2 = limitDistance(zone.d2);
  bytes[0] = d1 & 0xFF;                       // d1: low 8 bits
  bytes[1] = (d1 >> 8) | ((d2 & 0x0F) << 4);  // d1: high 4, d2: low 4
  bytes[2] = d2 >> 4;                         // d2: high 8 bits
}

// 4 bits per zone: an even zone takes bits 0-3 of the byte, an odd one 4-7.
static void packSignal(const Zone &zone, int i, uint8_t *signal) {
  uint8_t s1 = signalLevel(zone.d1, zone.s1);
  uint8_t s2 = signalLevel(zone.d2, zone.s2);
  uint8_t bits = s1 | (s2 << 2);
  if (i % 2 == 0) signal[i / 2] |= bits;
  else            signal[i / 2] |= bits << 4;
}

void packFrame(const RobotState &state, Frame &frame) {
  memset(&frame, 0, sizeof(frame));   // what is not filled below stays 0

  frame.version   = PROTOCOL_VERSION;
  frame.seq       = state.seq;
  frame.timeMs    = state.timeMs;
  frame.batteryMv = state.batteryMv;
  frame.rssi      = state.rssi;

  if (state.imuOk) {
    frame.flags |= FLAG_IMU_OK;
    frame.phi = lroundf(state.imu.phi * 100);
  }
  if (state.tofOk) {
    frame.flags |= FLAG_TOF_OK;
    for (int i = 0; i < TOF_ZONES; i++) {
      packDistances(state.tof.zones[i], frame.zones[i]);
      packSignal(state.tof.zones[i], i, frame.signal);
    }
  }
}
