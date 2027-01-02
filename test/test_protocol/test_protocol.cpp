// Checks the frame bytes on the PC: pio test -e native
// The main example is from docs/PROTOCOL.md.

#include <string.h>
#include <unity.h>
#include "ble/protocol.h"

static RobotState state;
static Frame frame;

void setUp() {
  memset(&state, 0, sizeof(state));
  state.imuOk = true;
  state.tofOk = true;
}

void tearDown() {}

static const uint8_t *frameBytes() {
  return (const uint8_t *)&frame;
}

static void test_example_from_document() {
  state.seq = 258;
  state.timeMs = 66000;
  state.imu.phi = -12.1f;
  state.batteryMv = 3900;
  state.rssi = -60;
  for (int i = 1; i <= 62; i++) {
    state.tof.zones[i] = {500, 1500, SIGNAL_HIGH, 1};   // d1, d2, s1, s2
  }
  state.tof.zones[63] = {500, 0, SIGNAL_MEDIUM, 0};

  packFrame(state, frame);

  // The document has flags 0x0F. Motors and commands don't exist yet: 0x03.
  const uint8_t header[16] = {0x01, 0x03, 0x02, 0x01, 0xD0, 0x01, 0x01, 0x00,
                              0x46, 0xFB, 0x3C, 0x0F, 0xC4, 0x00, 0x00, 0x00};
  TEST_ASSERT_EQUAL_HEX8_ARRAY(header, frameBytes(), 16);

  const uint8_t noTarget[3]   = {0x00, 0x00, 0x00};
  const uint8_t twoTargets[3] = {0xF4, 0xC1, 0x5D};
  const uint8_t oneTarget[3]  = {0xF4, 0x01, 0x00};
  TEST_ASSERT_EQUAL_HEX8_ARRAY(noTarget, frameBytes() + 16, 3);
  for (int i = 1; i <= 62; i++) {
    TEST_ASSERT_EQUAL_HEX8_ARRAY(twoTargets, frameBytes() + 16 + 3 * i, 3);
  }
  TEST_ASSERT_EQUAL_HEX8_ARRAY(oneTarget, frameBytes() + 16 + 3 * 63, 3);

  TEST_ASSERT_EQUAL_HEX8(0x70, frameBytes()[208]);
  for (int i = 209; i <= 238; i++) {
    TEST_ASSERT_EQUAL_HEX8(0x77, frameBytes()[i]);
  }
  TEST_ASSERT_EQUAL_HEX8(0x27, frameBytes()[239]);
}

static void test_far_distance_is_limited() {
  state.tof.zones[0] = {4095, 5000, 1, 1};
  packFrame(state, frame);
  const uint8_t expected[3] = {0xFF, 0xFF, 0xFF};
  TEST_ASSERT_EQUAL_HEX8_ARRAY(expected, frame.zones[0], 3);
}

static void test_signal_levels() {
  state.tof.zones[0] = {500, 1500, SIGNAL_MEDIUM - 1, SIGNAL_MEDIUM};
  state.tof.zones[1] = {500, 1500, SIGNAL_HIGH - 1, SIGNAL_HIGH};
  packFrame(state, frame);
  // zone 0: low 1, medium 2 -> 1 | 2 << 2 = 9. Zone 1: 2 | 3 << 2 = 14 = E.
  TEST_ASSERT_EQUAL_HEX8(0xE9, frame.signal[0]);
}

// A target with zero signal is still a target.
static void test_zero_signal_is_low() {
  state.tof.zones[0] = {500, 0, 0, 0};
  packFrame(state, frame);
  TEST_ASSERT_EQUAL_HEX8(0x01, frame.signal[0]);
}

static void test_angle_limits() {
  state.imu.phi = 180;
  packFrame(state, frame);
  TEST_ASSERT_EQUAL_INT16(18000, frame.phi);
  state.imu.phi = -179.99f;
  packFrame(state, frame);
  TEST_ASSERT_EQUAL_INT16(-17999, frame.phi);
}

// Old data of a lost sensor must not get into the frame.
static void test_lost_sensors_give_zeros() {
  state.imuOk = false;
  state.tofOk = false;
  state.imu.phi = 45;
  state.tof.zones[0] = {500, 1500, 200, 200};
  packFrame(state, frame);
  TEST_ASSERT_EQUAL_HEX8(0, frame.flags);
  TEST_ASSERT_EQUAL_INT16(0, frame.phi);
  TEST_ASSERT_EACH_EQUAL_HEX8(0, frameBytes() + 16, 224);
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_example_from_document);
  RUN_TEST(test_far_distance_is_limited);
  RUN_TEST(test_signal_levels);
  RUN_TEST(test_zero_signal_is_low);
  RUN_TEST(test_angle_limits);
  RUN_TEST(test_lost_sensors_give_zeros);
  return UNITY_END();
}
