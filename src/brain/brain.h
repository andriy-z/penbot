#pragma once

#include <Arduino.h>

// Collects the data of all sensors and keeps the latest state of the robot.
// Later it will also decide how to move and what to send over Bluetooth.

// Call once in setup(). brain takes the events of all sensors from eventQueue.
void brainStart(QueueHandle_t eventQueue);
