#pragma once

// Tilt sensor (GY-521). The task sleeps until the sensor says "new data
// ready" on the INT wire, then reads it and updates the tilt angle.

// Call once in setup(), after i2cBegin().
void imuStart();
