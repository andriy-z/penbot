#pragma once

// XIAO pins. Same map on the ordered PCB (hardware/controller-antenna) and on
// the sensor breadboard. Match the tables in README.md and docs/PCB.md.
// The breadboard has only the I2C and INT wires: no driver, no motors.
#define PIN_AIN2       D0   // right motor, channel A
#define PIN_AIN1       D1
#define PIN_STBY       D2   // driver STBY: 1 = run, 0 = sleep
#define PIN_BIN1       D3   // left motor, channel B
#define PIN_SDA        D4   // I2C of both sensors (Wire uses these pins by itself)
#define PIN_SCL        D5
// D6 is free
#define PIN_MPU_INT    D7   // output of the sensor: never drive this pin
#define PIN_TOF_INT    D8   // output of the sensor: never drive this pin
#define PIN_SENS_EN    D9   // PCB: 1 = sensors powered. Breadboard: not connected
#define PIN_BIN2       D10  // left motor, channel B

// I2C addresses (7-bit)
#define TOF_ADDR       0x29 // the same for both models
#define MPU_ADDR_LOW   0x68 // GY-521 with AD0 = 0 (PCB)
#define MPU_ADDR_HIGH  0x69 // GY-521 with AD0 = 1 (breadboard)

#define I2C_CLOCK_HZ   400000
#define SERIAL_BAUD    115200

// Tilt angle: 0 = chassis level, plus = top of the chassis leans forward.
// Both values depend on how the sensor is mounted: check by hand.
#define IMU_ANGLE_SIGN 1    // 1 or -1
#define IMU_ZERO_DEG   0.0f // sensor angle when the chassis is level

// Which distance sensor is connected: 7 = VL53L7CX (breadboard),
// 8 = VL53L8CX (PCB). Only the chosen one gets into the firmware.
#define TOF_MODEL      7
#define TOF_ZONES      64   // 8x8 grid

// Signal strength of a target, kcps/SPAD: below medium is "low". Not final:
// tune them without the protective film and write them into docs/PROTOCOL.md.
#define SIGNAL_MEDIUM  20
#define SIGNAL_HIGH    100

// Distance grid as the robot sees it: zone 0 is top left. How to turn the
// grid depends on how the sensor is mounted: check by hand for each model.
#if TOF_MODEL == 7
#define TOF_FLIP_ROWS  0    // 1 = swap top and bottom
#define TOF_FLIP_COLS  0    // 1 = swap left and right
#elif TOF_MODEL == 8
#define TOF_FLIP_ROWS  0
#define TOF_FLIP_COLS  0
#else
#error "TOF_MODEL must be 7 or 8"
#endif
