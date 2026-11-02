#pragma once

#include <Adafruit_BMP085.h>
#include <Adafruit_SCD30.h>
#include <PMserial.h>

extern Adafruit_BMP085 bmp;
extern Adafruit_SCD30 scd30;
extern SerialPM pms;
extern float bmpTemp;
extern int32_t bmpPressure;

void setupSensors();
void updateSensors();
