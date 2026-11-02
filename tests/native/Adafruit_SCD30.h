#pragma once
#include <Arduino.h>
class Adafruit_SCD30
{
public:
  int attempts = 0, failures = 0, intervalAttempts = 0, intervalFailures = 0;
  bool readable = true, available = true;
  float CO2 = 420, temperature = 23, relative_humidity = 45;
  uint16_t offset = 0, interval = 2, altitude = 0;
  bool begin(int) { return attempts++ >= failures; }
  uint16_t getTemperatureOffset() { return offset; }
  bool setTemperatureOffset(uint16_t value) { offset = value; return true; }
  uint16_t getMeasurementInterval() { return interval; }
  bool setMeasurementInterval(uint16_t value)
  {
    if (intervalAttempts++ < intervalFailures) return false;
    interval = value;
    return true;
  }
  uint16_t getAltitudeOffset() { return altitude; }
  bool setAltitudeOffset(uint16_t value) { altitude = value; return true; }
  bool dataReady() { return available; }
  bool read() { return readable; }
};
