#pragma once

// Піни XIAO. Збігаються зі схемою в hardware/ і таблицею в docs/SPEC.md,
// однакові для макета й для плати.
#define PIN_VBAT_ADC   D0   // середня точка дільника R1/R2 (етап 2+)
#define PIN_STBY       D2   // STBY драйвера: 1 = працює, 0 = спить (R4 тягне до 0)
#define PIN_SDA        D4   // I2C MPU-6050 (Wire бере ці піни сам)
#define PIN_SCL        D5
#define PIN_AIN1       D6   // лівий мотор, канал A
#define PIN_AIN2       D7
#define PIN_BIN1       D8   // правий мотор, канал B
#define PIN_BIN2       D9
#define PIN_MPU_INT    D10  // INT MPU-6050, поки не використовується

#define MPU_ADDR       0x68 // AD0 на GND

#define SERIAL_BAUD    115200
