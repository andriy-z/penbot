#include "brain.h"

#include <Arduino.h>
#include "config.h"
#include "events.h"

const uint32_t EVENT_TIMEOUT_MS = 20;     // wake up even without events
const uint32_t IMU_MAX_AGE_MS   = 100;    // normally a new angle every 10 ms
const uint32_t TOF_MAX_AGE_MS   = 200;    // normally a new grid every ~67 ms
const uint32_t PRINT_MS         = 500;

static QueueHandle_t eventQueue;          // where the sensors send their data

// The latest data of each sensor. received = at least one event came.
static ImuEvent lastImu;
static TofEvent lastTof;
static bool imuReceived = false;
static bool tofReceived = false;

// Events since the last print, to show how many come per second.
static int imuCount = 0;
static int tofCount = 0;

// A silent sensor sends nothing, so old data means that it is lost.
static bool imuIsFresh() {
  return imuReceived && millis() - lastImu.timeMs < IMU_MAX_AGE_MS;
}

static bool tofIsFresh() {
  return tofReceived && millis() - lastTof.timeMs < TOF_MAX_AGE_MS;
}

static void saveEvent(const Event &event) {
  switch (event.type) {
    case EVENT_IMU:
      lastImu = event.imu;
      imuReceived = true;
      imuCount++;
      break;
    case EVENT_TOF:
      lastTof = event.tof;
      tofReceived = true;
      tofCount++;
      break;
  }
}

static void printImu(float seconds) {
  if (!imuIsFresh()) {
    Serial.println("imu: no data");
    return;
  }
  Serial.print("phi:");
  Serial.print(lastImu.phi, 1);
  Serial.print(" hz:");
  Serial.println(imuCount / seconds, 0);
}

static void printTof(float seconds) {
  if (!tofIsFresh()) {
    Serial.println("tof: no data");
    return;
  }
  const Zone &middle = lastTof.zones[27];
  Serial.print("tof hz:");
  Serial.print(tofCount / seconds, 0);
  Serial.print(" zone 27: d1:");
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
      uint16_t d = lastTof.zones[row * 8 + col].d1;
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

  float seconds = passedMs / 1000.0f;
  Serial.println("--- state");
  printImu(seconds);
  printTof(seconds);
  imuCount = 0;
  tofCount = 0;
}

static void brainTask(void *) {
  static Event event;   // big: static, so it doesn't take the stack

  while (true) {
    // Sleep until an event comes, but not longer than the timeout.
    if (xQueueReceive(eventQueue, &event, ms2tick(EVENT_TIMEOUT_MS))) {
      saveEvent(event);
    }
    printSometimes();
  }
}

void brainStart(QueueHandle_t queue) {
  eventQueue = queue;
  // Stack 1024 words = 4 KB. Priority is higher than tof: reading a grid takes
  // long, and brain must not wait for it.
  xTaskCreate(brainTask, "brain", 1024, NULL, TASK_PRIO_NORMAL, NULL);
}
