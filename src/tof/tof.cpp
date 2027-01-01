#include "tof.h"

#include <Arduino.h>
#include "config.h"
#include "brain/events.h"
#include "tof_sensor.h"

const uint8_t  FRAME_HZ       = 15;     // the maximum for 8x8
const uint32_t INT_TIMEOUT_MS = 300;    // normally INT comes every ~67 ms
const int      MAX_BAD_READS  = 5;      // in a row: sensor is lost
const uint32_t RETRY_MS       = 1000;   // pause if a restart didn't help

static TaskHandle_t tofTaskHandle;
static QueueHandle_t eventQueue;    // where to send grids

// Big buffers: static, so they don't take the stack of the task.
static TofFrame frame;    // from the sensor
static Event event;       // for brain

// Runs on every INT pulse, only wakes the task.
static void onTofInt() {
  BaseType_t taskWoken = pdFALSE;
  vTaskNotifyGiveFromISR(tofTaskHandle, &taskWoken);
  portYIELD_FROM_ISR(taskWoken);
}

static bool setupSensor() {
  if (!tofSensorFind()) return false;

  // The sensor has no program of its own: send it 84 KB after every power-on.
  Serial.println("tof: loading the sensor firmware, a few seconds");
  if (!tofSensorLoadFirmware()) return false;
  Serial.println("tof: firmware loaded");

  ulTaskNotifyTake(pdTRUE, 0);            // forget INT pulses of the loading

  return tofSensorStart(FRAME_HZ);
}

// No INT pulse: find out what is broken, the INT wire or the whole sensor.
static void checkAndPrintNoInt() {
  bool ready = false;
  if (!tofSensorIsReady(ready)) {
    Serial.println("tof error: sensor doesn't answer on I2C");
  } else if (ready) {
    Serial.println("tof error: new data, but no INT pulses. Check the INT wire (D8)");
  } else {
    Serial.println("tof error: sensor answers, but doesn't measure");
  }
}

// Sleep until a new frame is ready, then read it into frame.
// Returns false (and prints why) if the sensor is lost.
static bool waitForFrame() {
  for (int i = 0; i < MAX_BAD_READS; i++) {
    bool gotInt = ulTaskNotifyTake(pdTRUE, ms2tick(INT_TIMEOUT_MS)) > 0;
    if (!gotInt) {
      checkAndPrintNoInt();
      return false;
    }
    if (tofSensorRead(frame)) return true;
  }
  Serial.println("tof error: INT works, but reading fails");
  return false;
}

// Status 5 and 9 mean a trusted distance, see docs/PROTOCOL.md.
static bool targetIsValid(int zone, int t) {
  uint8_t status = frame.status[zone][t];
  return (status == 5 || status == 9) && frame.mm[zone][t] > 0;
}

// Take the valid targets of one sensor zone, the nearest first. Only the ones
// found in this frame: the other cells may hold old numbers.
static Zone readZone(int sensorZone) {
  Zone z = {0, 0, 0, 0};
  for (int t = 0; t < frame.count[sensorZone]; t++) {
    if (!targetIsValid(sensorZone, t)) continue;

    uint16_t d = frame.mm[sensorZone][t];
    uint16_t s = min(frame.signal[sensorZone][t], (uint32_t)65535);
    if (z.d1 == 0) {              // first valid target
      z.d1 = d;
      z.s1 = s;
    } else if (d >= z.d1) {       // second one, farther
      z.d2 = d;
      z.s2 = s;
    } else {                      // second one, nearer: swap them
      z.d2 = z.d1;
      z.s2 = z.s1;
      z.d1 = d;
      z.s1 = s;
    }
  }
  return z;
}

// frame -> event, turned to the view of the robot: zone 0 is top left.
static void sendGrid() {
  event.type = EVENT_TOF;
  event.tof.timeMs = millis();
  for (int row = 0; row < 8; row++) {
    for (int col = 0; col < 8; col++) {
      int sensorRow = TOF_FLIP_ROWS ? 7 - row : row;
      int sensorCol = TOF_FLIP_COLS ? 7 - col : col;
      event.tof.zones[row * 8 + col] = readZone(sensorRow * 8 + sensorCol);
    }
  }
  xQueueSend(eventQueue, &event, 0);    // 0 = never wait: if full, drop it
}

// Main loop of the sensor. Returns only when the sensor is lost:
// true = it worked before that, false = not a single frame came.
static bool runSensor() {
  if (!waitForFrame()) return false;
  Serial.println("tof: INT and data OK");

  while (waitForFrame()) {
    sendGrid();
  }
  return true;
}

static void tofTask(void *) {
  // INT of this sensor is low when active: pull-up, react to the falling edge.
  pinMode(PIN_TOF_INT, INPUT_PULLUP);
  attachInterrupt(PIN_TOF_INT, onTofInt, FALLING);

  while (true) {
    if (setupSensor()) {
      bool worked = runSensor();
      if (worked) {                       // just lost: restart it right away
        Serial.println("tof: sensor lost, restarting it");
        continue;
      }
    }
    delay(RETRY_MS);                      // restart didn't help: wait a bit
  }
}

void tofStart(QueueHandle_t queue) {
  eventQueue = queue;
  // Stack 1024 words = 4 KB. Priority is lower than imu: the angle is more
  // urgent, and reading a grid takes long.
  xTaskCreate(tofTask, "tof", 1024, NULL, TASK_PRIO_LOW, &tofTaskHandle);
}
