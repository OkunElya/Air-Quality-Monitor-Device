#include "sensors.h"
#include "config.h"
#include "display_handling.hpp"
#include "sensor_health.h"
#include <cmath>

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
SensorHealth bmpHealth, scdHealth, pmsHealth;
void updatePMS();

template <typename Operation>
void requireSensor(Operation operation, const char *error)
{
  for (unsigned attempt = 0; attempt < 3; ++attempt)
  {
    if (operation()) return;
    Serial.println(error);
    if (attempt < 2) delay(250);
  }
  // Keep the failure visible and yield before rebooting to retry initialization.
  // The loop also remains safe if the platform restart function ever returns.
  for (;;)
  {
    simpleTextDisp(error);
    Serial.println("Sensor init failed; rebooting in 30 seconds");
    delay(30000);
    ESP.restart();
  }
}
}

void setupSensors()
{
  bmpHealth = scdHealth = pmsHealth = SensorHealth();
  pinMode(PMS_RES, OUTPUT);
  pinMode(PMS_SET, OUTPUT);
  digitalWrite(PMS_RES, HIGH);
  digitalWrite(PMS_SET, HIGH);
  simpleTextDisp("BME init..");

  requireSensor([] { return bmp.begin(BMP085_ULTRAHIGHRES); },
                "BMP init failed!");

  simpleTextDisp("SCD init..");
  requireSensor([] { return scd30.begin(0x61); }, "SCD init failed!");

  if (scd30.getTemperatureOffset() != (uint16_t)(SCD_TEMP_OFFSET * 100))
  {
    requireSensor([] {
      return scd30.setTemperatureOffset(static_cast<uint16_t>(SCD_TEMP_OFFSET * 100));
    }, "SCD temp offset fail!");
    Serial.print("Updated offset to: ");
    Serial.println(SCD_TEMP_OFFSET);
  }

  if (scd30.getMeasurementInterval() != SCD_MEASUREMENT_INTERVAL)
  {
    requireSensor([] { return scd30.setMeasurementInterval(SCD_MEASUREMENT_INTERVAL); },
                  "SCD interval fail!");
    Serial.print("Updated measurement interval to: ");
    Serial.println(SCD_MEASUREMENT_INTERVAL);
  }

  // Pressure alone cannot distinguish elevation from weather. Keep the stored
  // compensation unless a known, compile-time-validated altitude is configured.
  if (SCD_ALTITUDE_METERS >= 0 &&
      scd30.getAltitudeOffset() != static_cast<uint16_t>(SCD_ALTITUDE_METERS))
  {
    requireSensor([] {
      return scd30.setAltitudeOffset(static_cast<uint16_t>(SCD_ALTITUDE_METERS));
    }, "SCD altitude fail!");
    Serial.println("SCD altitude adjustment successful.");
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

  simpleTextDisp("periph.init done.");

}

namespace {
void updatePMS()
{
  pms.read();
  if (pms.status == pms.OK) pmsHealth.success(millis());
  else pmsHealth.failure();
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
    const float temperature = bmp.readTemperature();
    const int32_t pressure = bmp.readPressure();
    if (std::isfinite(temperature) && temperature >= -273.15f && temperature <= 327.67f &&
        pressure > 0 && static_cast<uint32_t>(pressure) <= UINT32_MAX / 10u)
    {
      bmpTemp = temperature;
      bmpPressure = pressure;
      bmpHealth.success(millis());
    }
    else bmpHealth.failure();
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
      if (!scd30.read() || !std::isfinite(scd30.CO2) ||
          !std::isfinite(scd30.temperature) || !std::isfinite(scd30.relative_humidity) ||
          scd30.CO2 < 0 || scd30.CO2 > 65534 ||
          scd30.temperature < -273.15f || scd30.temperature > 327.67f ||
          scd30.relative_humidity < 0 || scd30.relative_humidity > 100)
      {
        scdHealth.failure();
        Serial.println("Error reading sensor data");
      }
      else scdHealth.success(millis());
    }
  }
}

bool bmpDataValid() { return bmpHealth.fresh(millis(), 6000); }
bool scdDataValid() { return scdHealth.fresh(millis(), SCD_MEASUREMENT_INTERVAL * 3000u); }
bool pmsDataValid() { return pmsHealth.fresh(millis(), 30000); }
uint8_t sensorDataStatus()
{
  return (bmpDataValid() ? 1 : 0) | (scdDataValid() ? 2 : 0) | (pmsDataValid() ? 4 : 0);
}
