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
bool bmpDataValid();
bool scdDataValid();
bool pmsDataValid();
// Bits 0/1/2: BMP/SCD/PMS have a fresh, successful sample.
uint8_t sensorDataStatus();
