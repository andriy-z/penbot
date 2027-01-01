// Distance sensor VL53L7CX: the functions of tof_sensor.h.
// Keep in step with tof_vl53l8cx.cpp: only the ST driver differs.

#include "config.h"
#if TOF_MODEL == 7

#include <vl53l7cx_api.h>
#include "tof_sensor.h"

static_assert(TOF_TARGETS == VL53L7CX_NB_TARGET_PER_ZONE, "see platform.h");

// Big buffers: static, so they don't take the stack of the task.
static VL53L7CX_Configuration sensor;
static VL53L7CX_ResultsData results;

// Every driver function returns 0 = OK. Prints the step that failed.
static bool check(uint8_t status, const char *step) {
  if (status == 0) return true;
  Serial.print("tof error: ");
  Serial.print(step);
  Serial.print(", status = ");
  Serial.println(status);
  return false;
}

bool tofSensorFind() {
  sensor.platform.address = TOF_ADDR;

  uint8_t alive = 0;
  if (vl53l7cx_is_alive(&sensor, &alive) != 0) {
    Serial.println("tof error: sensor not found. Check sensor power, GND and wires");
    return false;
  }
  if (!alive) {
    Serial.println("tof error: the sensor is not VL53L7CX. Check TOF_MODEL in config.h");
    return false;
  }
  Serial.println("tof: VL53L7CX found");
  return true;
}

bool tofSensorLoadFirmware() {
  return check(vl53l7cx_init(&sensor), "firmware loading");
}

bool tofSensorStart(uint8_t hz) {
  return check(vl53l7cx_set_resolution(&sensor, VL53L7CX_RESOLUTION_8X8), "resolution")
      && check(vl53l7cx_set_ranging_frequency_hz(&sensor, hz), "frequency")
      && check(vl53l7cx_set_ranging_mode(&sensor, VL53L7CX_RANGING_MODE_CONTINUOUS), "mode")
      && check(vl53l7cx_set_target_order(&sensor, VL53L7CX_TARGET_ORDER_CLOSEST), "target order")
      && check(vl53l7cx_start_ranging(&sensor), "start");
}

bool tofSensorIsReady(bool &ready) {
  uint8_t isReady = 0;
  if (vl53l7cx_check_data_ready(&sensor, &isReady) != 0) return false;
  ready = isReady;
  return true;
}

bool tofSensorRead(TofFrame &frame) {
  if (vl53l7cx_get_ranging_data(&sensor, &results) != 0) return false;

  for (int zone = 0; zone < TOF_ZONES; zone++) {
    // The sensor may find more targets than we have room for.
    frame.count[zone] = min((int)results.nb_target_detected[zone], TOF_TARGETS);

    for (int t = 0; t < TOF_TARGETS; t++) {
      int i = zone * TOF_TARGETS + t;
      frame.mm[zone][t]     = results.distance_mm[i];
      frame.signal[zone][t] = results.signal_per_spad[i];
      frame.status[zone][t] = results.target_status[i];
    }
  }
  return true;
}

#endif
