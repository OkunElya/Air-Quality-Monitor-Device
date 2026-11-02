#include "sensors.h"
#include "config.h"
#include "display_handling.hpp"

Adafruit_SCD30 scd30;
// I2C device at address 0x77 bmp180 +
Adafruit_BMP085 bmp;
float bmpTemp = 0;
int32_t bmpPressure = 0;
// UART  2 (PMSA003) set on 32 REset on 33
SerialPM pms(PMSA003, Serial2);


namespace {
unsigned long lastBmp = 0;
unsigned long lastPms = 0;
unsigned long lastScd = 0;
void updatePMS();
}

void setupSensors()
{
  pinMode(PMS_RES, OUTPUT);
  pinMode(PMS_SET, OUTPUT);
  digitalWrite(PMS_RES, HIGH);
  digitalWrite(PMS_SET, HIGH);
  simpleTextDisp("BME init..");

  if (!bmp.begin(BMP085_ULTRAHIGHRES)) // latency is not an issue
  {
    Serial.println("Could not find a valid BMP sensor, check wiring!");
    for (;;)
      ;
  }

  simpleTextDisp("SCD init..");
  if (!scd30.begin(0x61))
  {
    Serial.println("Failed to find SCD30 chip");
    for (;;)
      ;
  }

  if (scd30.getTemperatureOffset() != (uint16_t)(SCD_TEMP_OFFSET * 100))
  {
    if (!scd30.setTemperatureOffset((uint16_t)(SCD_TEMP_OFFSET * 100)))
    {
      Serial.println("Failed to set scd parameters");
      simpleTextDisp("scd temp offset \nset fail!");
      for (;;)
        ;
    }
    Serial.print("Updated offset to: ");
    Serial.println(SCD_TEMP_OFFSET);
  }

  if (scd30.getMeasurementInterval() != SCD_MEASUREMENT_INTERVAL)
  {
    if (!scd30.setMeasurementInterval(SCD_MEASUREMENT_INTERVAL))
    {
      Serial.println("Failed to set measurement interval");
      simpleTextDisp("scd interval \nset fail!");
      for (;;)
        ;
    }
    Serial.print("Updated measurement interval to: ");
    Serial.println(SCD_MEASUREMENT_INTERVAL);
  }

  float bmpAltitude = bmp.readAltitude();
  Serial.print("Current BMP altitude: ");
  Serial.println(bmpAltitude);

  float scdAltitude = scd30.getAltitudeOffset();
  Serial.print("Current SCD altitude: ");
  Serial.println(scdAltitude);

  // Compare altitudes and adjust if the difference is significant
  if (abs(bmpAltitude - scdAltitude) > 50)
  {
    Serial.println("Significant altitude deviation detected. Adjusting SCD altitude...");
    if (!scd30.setAltitudeOffset((uint16_t)bmpAltitude))
    {
      Serial.println("Failed to adjust SCD altitude.");
      simpleTextDisp("SCD altitude adj. fail!");
      for (;;)
        ;
    }
    else
    {
      Serial.println("SCD altitude adjustment successful.");
    }
  }

  simpleTextDisp("SCD warming up...");

  for (int i = 0; i <= 120; i++) // Loop for 120 seconds
  {
    showProgress("SCD warming up...", i, 120);
    delay(1000); // Wait for 1 second
  }
  simpleTextDisp("SCD warmup complete.");
  simpleTextDisp("PMS init..");
  pms.init();
  // delay(1000);
  // pms.read();//fails,don't want to make setup slower
  // if (!pms.OK)
  // {
  //   Serial.println("Failed to initialize PMSX003");
  //   for (;;)
  //     ;
  // }

  simpleTextDisp("periph.init done.");

}

namespace {
void updatePMS()
{
  pms.read();
  switch (pms.status)
  {
  case pms.OK:
    Serial.printf("PM1.0 %2d, PM2.5 %2d, PM10 %2d [ug/m3]\n",
                  pms.pm01, pms.pm25, pms.pm10);
    Serial.printf("N0.3 %4d, N0.5 %3d, N1.0 %2d, N2.5 %2d, N5.0 %2d, N10 %2d [#/100cc]\n",
                  pms.n0p3, pms.n0p5, pms.n1p0, pms.n2p5, pms.n5p0, pms.n10p0);
    break;
  case pms.ERROR_TIMEOUT:
    Serial.println(F(PMS_ERROR_TIMEOUT));
    break;
  case pms.ERROR_MSG_UNKNOWN:
    Serial.println(F(PMS_ERROR_MSG_UNKNOWN));
    break;
  case pms.ERROR_MSG_HEADER:
    Serial.println(F(PMS_ERROR_MSG_HEADER));
    break;
  case pms.ERROR_MSG_BODY:
    Serial.println(F(PMS_ERROR_MSG_BODY));
    break;
  case pms.ERROR_MSG_START:
    Serial.println(F(PMS_ERROR_MSG_START));
    break;
  case pms.ERROR_MSG_LENGTH:
    Serial.println(F(PMS_ERROR_MSG_LENGTH));
    break;
  case pms.ERROR_MSG_CKSUM:
    Serial.println(F(PMS_ERROR_MSG_CKSUM));
    break;
  case pms.ERROR_PMS_TYPE:
    Serial.println(F(PMS_ERROR_PMS_TYPE));
    break;
  default:
    Serial.println(F("Unknown error"));
    break;
  }
}
} // namespace

void updateSensors()
{
  unsigned long int ms = millis();
  if (ms - lastBmp > 2000)
  {
    lastBmp = ms;
    bmpTemp = bmp.readTemperature();
    bmpPressure = bmp.readPressure();
  }
  if (ms - lastPms > 10000)
  {
    updatePMS();
    lastPms = ms;
  }
  if (ms - lastScd > 1000)
  {
    lastScd = ms;
    if (scd30.dataReady())
    {
      if (!scd30.read())
      {
        Serial.println("Error reading sensor data");
      }
    }
  }
}
