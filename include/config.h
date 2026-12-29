#pragma once

// XIAO pins of the BREADBOARD. Match the table in docs/SPEC.md.
// The PCB (hardware/controller-antenna) has a different pin map: docs/PCB.md.
#define PIN_VBAT_ADC   D0   // not used yet; the PCB measures the battery inside XIAO
#define PIN_STBY       D2   // driver STBY: 1 = run, 0 = sleep (R4 pulls to 0)
#define PIN_SDA        D4   // MPU-6050 I2C (Wire uses these pins by itself)
#define PIN_SCL        D5
#define PIN_AIN1       D6   // left motor, channel A
#define PIN_AIN2       D7
#define PIN_BIN1       D8   // right motor, channel B
#define PIN_BIN2       D9
#define PIN_MPU_INT    D10  // MPU-6050 INT, not used yet

#define MPU_ADDR       0x68 // AD0 tied to GND
                            // our module answers WHO_AM_I = 0x70 (MPU-6500 clone)

#define SERIAL_BAUD    115200
