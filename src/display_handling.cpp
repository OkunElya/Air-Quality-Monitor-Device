#include "display_handling.hpp"
#include "config.h"
#include "sensors.h"
#include "button.hpp"
#include "bluetooth_handling.hpp"
#include "calibration_flow.h"

#include <Adafruit_SSD1306.h>
#include <Fonts/FreeSans12pt7b.h>

namespace {
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT);
bool keepDisplayOn = false;
CalibrationFlow calibration;
bool calibrationSucceeded = false;
int currentMenu = 0;
unsigned long dispLastUsed = 1;
void mainScreen();
void scdBmpScreen();
void updateCalibration();
void PMScreen();
}

bool setupDisplay()
{
  return display.begin(SSD1306_SWITCHCAPVCC, 0x3C);
}

void finishDisplaySetup()
{
  display.ssd1306_command(SSD1306_SETCONTRAST);
  display.ssd1306_command(2);
  display.clearDisplay();
  display.display();
  dispLastUsed = millis();
}

void simpleTextDisp(const char *text)
{
  display.setFont();
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);
  display.print(text);
  display.display();
}

void showProgress(const char *text, int elapsed, int total)
{
  display.setFont();
  display.clearDisplay();
  display.setCursor(0, 0);
  display.print(text);
  display.setCursor(0, 16);
  display.print("Progress: ");
  display.print(elapsed);
  display.print(" / ");
  display.print(total);
  display.print(" sec");
  display.display();
}

void setDisplayAlwaysOn(bool enabled)
{
  keepDisplayOn = enabled;
  dispLastUsed = millis();
}

void setDisplayMenu(uint8_t menu)
{
  if (menu <= 2)
  {
    currentMenu = menu;
    dispLastUsed = millis();
  }
}

bool displayCalibrationActive() { return calibration.active(); }

void updateDisp()
{
  if (calibration.active())
  {
    updateCalibration();
    dispLastUsed = millis();
    return;
  }
  long unsigned int upPressLen = bup();
  if (upPressLen > 1000)
  {
    // enter calibration menu
    calibration.begin();
    updateCalibration();
    dispLastUsed = millis();
    return;
  }
  else if (upPressLen)
  {
    dispLastUsed = millis();
    currentMenu--;
    if (currentMenu < 0)
    {
      currentMenu = 2;
    }
  }
  if (bdw())
  {
    dispLastUsed = millis();
    currentMenu++;
    if (currentMenu > 2)
    {
      currentMenu = 0;
    }
  }

  long unsigned int pressLen = bce(); // long press (>1000ms) to enable constant display

  if (pressLen)
  {
    Serial.print("Press length: ");
    Serial.println(pressLen);
    dispLastUsed = millis();
    if (pressLen < 1000)
    {
      currentMenu = 0;
    }
    else
    {
      keepDisplayOn = !keepDisplayOn;
      simpleTextDisp(keepDisplayOn ? "dimming:false" : "dimming:true");
      delay(500);
    }
  }

  display.setFont(); // reset to default font
  display.setCursor(120, 0);
  if (bleDeviceConnected())
  {
    display.print("O");
  }
  else
  {
    display.print("X");
  }
  if ((!keepDisplayOn) && ((millis() - dispLastUsed) > TIME_BEFORE_DIMMING)) // if display is disabled
  {
    display.clearDisplay();
    display.display();
    return;
  }

  switch (currentMenu)
  {
  case 0:
    mainScreen();
    break;
  case 1:
    scdBmpScreen();
    break;
  case 2:
    PMScreen();
    break;
  default:
    break;
  }
}

namespace {
void scdBmpScreen()
{
  display.setFont(); // reset to default font
  display.setCursor(0, 0);
  if (bmpDataValid())
  {
    display.print("BMP:\nPress:");
    display.println(bmpPressure);
    display.print("Temp:");
    display.println(bmpTemp);
  }
  else display.println("BMP: unavailable\n");
  if (scdDataValid())
  {
    display.print("SCD:\nTemp:");
    display.println(scd30.temperature);
    display.print("Humid: ");
    display.print(scd30.relative_humidity);
    display.println(" %");
    display.print("CO2: ");
    display.print(scd30.CO2, 3);
    display.println(" ppm");
  }
  else display.println("SCD: unavailable");

  display.display();
  display.clearDisplay();
}

void PMScreen()
{
  display.setFont(); // reset to default font
  display.setCursor(0, 0);
  if (!pmsDataValid())
  {
    display.println("PMS: unavailable");
    display.display();
    display.clearDisplay();
    return;
  }
  display.print(" Particles:[ug/m3]");
  display.print("\n");
  display.print("PM 1.0: ");
  display.print(pms.pm01);
  display.print("\n");

  display.print("PM 2.5: ");
  display.print(pms.pm25);
  display.print("\n");

  display.print("PM 10.0: ");
  display.print(pms.pm10);

  // conc

  display.print("\n Number conc [cc] \n");
  display.print("N0.3:");
  display.print(pms.n0p3);
  display.print(" 0.5:");
  display.print(pms.n0p5);

  display.print("\n 1.0: ");
  display.print(pms.n1p0);
  display.print(" 2.5:");
  display.print(pms.n2p5);

  display.print("\n 5.0: ");
  display.print(pms.n5p0);
  display.print(" 10:");
  display.print(pms.n10p0);

  display.display();
  display.clearDisplay();
}

void updateCalibration()
{
  const uint32_t now = millis();
  const uint32_t up = bup(), center = bce(), down = bdw();
  const auto action = calibration.step(now, up, center, down);
  if (action == CalibrationFlow::Action::ToggleAutomatic)
  {
    if (!scd30.selfCalibrationEnabled(!scd30.selfCalibrationEnabled()))
      calibration.showMessage("Autocalib failed!", now);
  }
  else if (action == CalibrationFlow::Action::ApplyReference)
    calibrationSucceeded = scd30.forceRecalibrationWithReference(calibration.reference);

  display.setFont();
  display.clearDisplay();
  display.setCursor(0, 0);
  switch (calibration.phase)
  {
  case CalibrationFlow::Phase::Menu:
    display.println("Calibration Screen");
    display.print("Autocalib:");
    display.println(scd30.selfCalibrationEnabled() ? "enabled" : "disabled");
    display.println("Force calib wizard");
    display.println("Hold center to exit");
    display.setCursor(0, 56);
    display.print("Last force ref:");
    display.print(scd30.getForcedCalibrationReference());
    display.fillRect(0, (calibration.selection + 1) * 8,
                     display.width(), 8, SSD1306_INVERSE);
    break;
  case CalibrationFlow::Phase::Input:
    display.println("Input current PPM");
    display.println("Hold center: submit");
    display.setCursor(0, 25);
    display.print(calibration.prefix * 10 + calibration.digit);
    display.fillRect(calibration.digits * 7, 25, 7, 10, SSD1306_INVERSE);
    break;
  case CalibrationFlow::Phase::Countdown:
    display.println("CALIBRATION WAIT");
    display.print((now - calibration.started) / 1000);
    display.print(" / 120 sec");
    break;
  case CalibrationFlow::Phase::Result:
    display.println(calibrationSucceeded ? "Calibration success!" : "Calibration failed!");
    display.println("Center to continue");
    break;
  case CalibrationFlow::Phase::Message:
    display.print(calibration.message);
    break;
  case CalibrationFlow::Phase::Inactive:
    break;
  }
  display.display();
  display.clearDisplay();
}

void mainScreen()
{
  display.setFont();
  display.setCursor(0, 4);
  display.print("Co2\nppm");

  display.setFont(&FreeSans12pt7b);
  display.setCursor(19, 18);
  if (scdDataValid()) display.print(int(scd30.CO2));
  else display.print("--");
  //
  display.setFont();
  display.setCursor(0, 4 + 20);
  display.print("PM2.5\nug/m3");

  display.setFont(&FreeSans12pt7b);
  display.setCursor(31, 18 + 20);
  if (pmsDataValid()) display.print(int(pms.pm25));
  else display.print("--");

  //
  display.setFont();
  display.setCursor(86, 48);
  if (scdDataValid() && bmpDataValid())
    display.print((scd30.temperature + bmpTemp - 1.5f) / 2, 1);
  else if (scdDataValid()) display.print(scd30.temperature, 1);
  else if (bmpDataValid()) display.print(bmpTemp - 1.5f, 1);
  else display.print("--");
  display.print("C");

  display.setCursor(86, 56);
  if (scdDataValid()) display.print(scd30.relative_humidity);
  else display.print("--");
  display.print("%");

  display.setCursor(0, 48);
  if (bmpDataValid()) display.print(bmpPressure / 133.322387415);
  else display.print("--");
  display.setCursor(0, 56);

  display.print("mmHg");

  display.display();
  display.clearDisplay();
}
} // namespace
