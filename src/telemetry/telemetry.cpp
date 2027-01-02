#include "telemetry.h"

#include <Arduino.h>
#include "ble/ble.h"
#include "ble/protocol.h"
#include "sensor_data.h"

const uint32_t FRAME_MS       = 67;     // ~15 times per second, as the grid
const uint32_t PRINT_MS       = 500;
const uint32_t IMU_MAX_AGE_MS = 100;    // normally a new angle every 10 ms
const uint32_t TOF_MAX_AGE_MS = 200;    // normally a new grid every ~67 ms

static QueueHandle_t imuMailbox;
static QueueHandle_t tofMailbox;

// Big, so static: they don't take the stack of the task.
static RobotState state;
static Frame frame;

static int sentCount = 0;               // frames sent since the last print

// Copy the latest data out of the mailboxes. A lost sensor puts nothing new
// there, so old data means that there is no data.
static void readSensors() {
  state.imuOk = xQueuePeek(imuMailbox, &state.imu, 0)
                && millis() - state.imu.timeMs < IMU_MAX_AGE_MS;
  state.tofOk = xQueuePeek(tofMailbox, &state.tof, 0)
                && millis() - state.tof.timeMs < TOF_MAX_AGE_MS;
}

static void sendFrame() {
  state.seq++;                          // also if not sent: the PC sees a gap
  state.timeMs = state.tofOk ? state.tof.timeMs : millis();
  state.batteryMv = 0;                  // not measured yet
  state.rssi = bleRssi();

  packFrame(state, frame);
  if (bleSendFrame(frame)) sentCount++;
}

static void printBle(float seconds) {
  if (bleIsReady()) {
    Serial.print("ble: frames per second:");
    Serial.print(sentCount / seconds, 0);
    Serial.print(" rssi:");
    Serial.println(state.rssi);
  } else if (bleIsConnected()) {
    Serial.println("ble: connected, but no subscription or MTU is below 243");
  } else {
    Serial.println("ble: not connected");
  }
}

static void printImu() {
  if (!state.imuOk) {
    Serial.println("imu: no data");
    return;
  }
  Serial.print("imu: phi:");
  Serial.println(state.imu.phi, 1);
}

static void printTof() {
  if (!state.tofOk) {
    Serial.println("tof: no data");
    return;
  }
  const Zone &middle = state.tof.zones[27];
  Serial.print("tof: zone 27: d1:");
  Serial.print(middle.d1);
  Serial.print(" s1:");
  Serial.print(middle.s1);
  Serial.print(" d2:");
  Serial.print(middle.d2);
  Serial.print(" s2:");
  Serial.println(middle.s2);

  for (int row = 0; row < 8; row++) {
    char line[64];
    int len = 0;
    for (int col = 0; col < 8; col++) {
      uint16_t d = state.tof.zones[row * 8 + col].d1;
      if (d > 0) len += snprintf(line + len, sizeof(line) - len, "%5u", d);
      else       len += snprintf(line + len, sizeof(line) - len, "    -");
    }
    Serial.println(line);
  }
}

// Print the whole state twice per second.
static void printSometimes() {
  static uint32_t lastPrintMs = 0;
  uint32_t passedMs = millis() - lastPrintMs;
  if (passedMs < PRINT_MS) return;
  lastPrintMs += passedMs;

  Serial.println("--- state");
  printBle(passedMs / 1000.0f);
  printImu();
  printTof();
  sentCount = 0;
}

static void telemetryTask(void *) {
  TickType_t lastWake = xTaskGetTickCount();

  while (true) {
    readSensors();
    sendFrame();
    printSometimes();
    // Unlike delay(67), it counts from the last wake-up, so the time spent on
    // the work above doesn't slow down the rhythm.
    vTaskDelayUntil(&lastWake, ms2tick(FRAME_MS));
  }
}

void telemetryStart(QueueHandle_t imuBox, QueueHandle_t tofBox) {
  imuMailbox = imuBox;
  tofMailbox = tofBox;
  // Stack 1024 words = 4 KB. Priority is higher than tof: reading a grid takes
  // long, and the frames must not wait for it.
  xTaskCreate(telemetryTask, "telemetry", 1024, NULL, TASK_PRIO_NORMAL, NULL);
}
