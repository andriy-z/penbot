#pragma once

#include <Arduino.h>

// Takes the latest data of the sensors and sends it to the PC as a frame,
// 15 times per second. Also prints the state in Serial.
// Only shows data: it decides nothing about movement.

// Call once in setup(), after bleStart(). The mailboxes hold ImuData and
// TofData, see sensor_data.h.
void telemetryStart(QueueHandle_t imuMailbox, QueueHandle_t tofMailbox);
