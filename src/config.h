#pragma once

// Keep secrets out of version control. See secrets.example.h.
#if __has_include("secrets.h")
#include "secrets.h"
#endif
#ifndef BLE_SECRET_KEY
#define BLE_SECRET_KEY ""
#endif

#define SERIAL_BAUD 115200
#define PMS_BAUD 9600
#define I2C_SDA 22
#define I2C_SCL 19
#define PMS_RES 33
#define PMS_SET 32
#define B_UP 25
#define B_CE 26
#define B_DW 27
#define BUTTON_DEBOUNCE_TIME 20 // milliseconds, as in Hardly-Working
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define TIME_BEFORE_DIMMING 15000
#define SCD_TEMP_OFFSET 2.0f
#define SCD_MEASUREMENT_INTERVAL 15 // seconds
// -1 preserves the sensor's stored altitude; otherwise use known meters above sea level.
#define SCD_ALTITUDE_METERS -1
static_assert(SCD_ALTITUDE_METERS >= -1 && SCD_ALTITUDE_METERS <= 65535,
              "SCD altitude must be -1 (preserve) or fit an unsigned 16-bit meter value");
#define BLE_ATT_MTU 64 // At least 38 for the largest authenticated command.
static_assert(BLE_ATT_MTU >= 38, "BLE MTU must fit authenticated controls");

#define SERVICE_UUID "181A"
#define BLE_CONTROL_SERVICE_UUID "b0d539a0-d598-4b47-bf4b-1076940e6180"
#define BLE_SALT_CHAR_UUID "8e87024a-52fd-4d54-9891-27b248a6a0d8"
#define BLE_COMMAND_CHAR_UUID "b0d539a1-d598-4b47-bf4b-1076940e6180"
#define BLE_SENSOR_STATUS_CHAR_UUID "b0d539a2-d598-4b47-bf4b-1076940e6180"
