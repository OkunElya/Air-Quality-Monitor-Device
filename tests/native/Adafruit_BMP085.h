#pragma once
#include <Arduino.h>
constexpr int BMP085_ULTRAHIGHRES = 3;
class Adafruit_BMP085
{
public:
  int attempts = 0, failures = 0;
  float temperature = 22;
  int32_t pressure = 101325;
  bool begin(int) { return attempts++ >= failures; }
  float readTemperature() { return temperature; }
  int32_t readPressure() { return pressure; }
};
