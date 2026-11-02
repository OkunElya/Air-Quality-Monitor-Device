#include <Arduino.h>
#include <Wire.h>

#include "config.h"
#include "sensors.h"
#include "display_handling.hpp"
#include "button.hpp"
#include "bluetooth_handling.hpp"

void setup()
{
  Serial.begin(SERIAL_BAUD);
  Wire.begin(I2C_SDA, I2C_SCL);
  Serial2.begin(PMS_BAUD);

  if (!setupDisplay())
  {
    Serial.println(F("SSD1306 allocation failed"));
    for (;;) delay(1000);
  }

  setupSensors();
  if (!setupBtn())
  {
    simpleTextDisp("Button init failed!");
    for (;;) delay(1000);
  }
  simpleTextDisp("BLE init...");
  initBLE();
  finishDisplaySetup();
  Serial.println("STARTED!");
}

void loop()
{
  processBLECommands();
  updateSensors();
  updateBLEValues();
  updateDisp();
}
