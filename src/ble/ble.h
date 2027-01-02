#pragma once

#include <Arduino.h>
#include "protocol.h"

// Bluetooth connection with the PC. The robot is visible as "penbot", one PC
// can connect at a time. Knows nothing about sensors and motors.

// Call once in setup(). After that Bluetooth works in its own tasks.
// Returns false (and prints why) if Bluetooth didn't start.
bool bleStart();

bool bleIsConnected();

// Can we send: the PC has subscribed and a frame fits into one packet.
bool bleIsReady();

// Send one frame. Returns false if it wasn't sent.
// With a weak connection it can wait up to 100 ms for a free place.
bool bleSendFrame(const Frame &frame);

// Signal strength of the PC in dBm, for example -60. 0 = unknown.
int8_t bleRssi();
