#include "display_handling.hpp"
#include "config.h"
#include "sensors.h"
#include "button.hpp"
#include "bluetooth_handling.hpp"

#include <Adafruit_SSD1306.h>
#include <Fonts/FreeSans12pt7b.h>

namespace {
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT);
bool keepDisplayOn = false;
bool calibrationActive = false;
int currentMenu = 0;
unsigned long dispLastUsed = 1;
void mainScreen();
void scdBmpScreen();
void CalibScreen();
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

bool displayCalibrationActive() { return calibrationActive; }

void updateDisp()
{
  long unsigned int upPressLen = bup();
  if (upPressLen > 1000)
  {
    // enter calibration menu
    calibrationActive = true;
    CalibScreen();
    calibrationActive = false;
    dispLastUsed = millis();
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
  display.print("BMP:\nPress:");
  display.print(bmpPressure);
  display.print("\n");

  display.print("Temp:");
  display.print(bmpTemp);
  display.print("\n");

  display.print("SCD:\nTemp:");
  display.println(scd30.temperature);

  display.print("Humid: ");
  display.print(scd30.relative_humidity);
  display.println(" %");

  display.print("CO2: ");
  display.print(scd30.CO2, 3);
  display.println(" ppm");
  display.println("");

  display.display();
  display.clearDisplay();
}

void PMScreen()
{
  display.setFont(); // reset to default font
  display.setCursor(0, 0);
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

void CalibScreen()
{
  int currentSelection = 0;
  int itemCount = 2;
  int textHeight = 8;

  while (true)
  {
    processBLECommands();
    long unsigned int btnPressTime = bce();
    if (btnPressTime > 3000)
    {
      break; // exit from the calibration
    }

    display.setFont(); // reset to default font
    display.setCursor(20, 0);
    display.print("Calibration Screen");

    display.setCursor(0, 8);
    display.print("Autocalib:");
    display.print(scd30.selfCalibrationEnabled() ? "enabled" : "disabled");
    display.setCursor(0, 16);
    display.print("Force calib wisard");
    display.setCursor(0, 24);
    display.print("Hold square to exit.");

    display.setCursor(0, 56);
    display.print("Last force ref:");
    display.print(scd30.getForcedCalibrationReference());

    if (btnPressTime)
    {
      switch (currentSelection)
      {
      case 0:
        scd30.selfCalibrationEnabled(!scd30.selfCalibrationEnabled());
        break;
      case 1:
      {
        int realPPM = 0;
        int currentNum = 0;
        int digitCounter = 0;
        while (true)
        {
          processBLECommands();

          long unsigned int bcet = bce();

          display.setCursor(10, 0);
          display.print("Input current PPM");

          display.setCursor(0, 25);
          display.print((realPPM*10)+currentNum);
          display.fillRect((digitCounter) * 7, 25, 7, 10, SSD1306_INVERSE); // Highlight current digit
          display.display();
          display.clearDisplay();


          auto bupt = bup();
          auto bdwt = bdw();
          if (max(bupt, bdwt) > 3000)
          {
            simpleTextDisp("Canceled!");
            delay(1000);
            break;
          }

          if (bupt)
          {
            currentNum = (currentNum + 1) % 10;
          }
          if (bdwt)
          {
            currentNum = (currentNum + 9) % 10;
          }
          if (bcet)
          {
            realPPM *= 10;
            realPPM += currentNum;
            if (realPPM > 2000 || realPPM < 0)
            {
              simpleTextDisp("Bad number for ref!");
              delay(1000);
              break;
            }
            digitCounter++;
            currentNum = 0;
          }
          if (bcet > 3000)
          {
            simpleTextDisp("wait before calib:");

            for (int i = 0; i <= 120; i++) // Loop for 120 seconds
            {
              processBLECommands();
              display.clearDisplay();
              display.setCursor(0, 0);
              display.print("CALIBRATION WAIT");
              display.setCursor(0, 16);
              display.print("Progress: ");
              display.print(i);
              display.print(" / 120 sec");
              display.display();
              delay(1000); // Wait for 1 second
            }
            bool resp = scd30.forceRecalibrationWithReference(realPPM);
            if (resp)
            {
              simpleTextDisp("Calibration successful!");
            }
            else
            {
              simpleTextDisp("Calibration failed!");
            }
            delay(1000);
            while (!bce())
            {
              processBLECommands();
              delay(1);
            }
            break; // exit from the calibration
          }
        }
      }
      break;
      default:
        break;
      }
    }

    int yOffset = (currentSelection + 1) * textHeight;
    display.fillRect(0, yOffset, display.width(), textHeight, SSD1306_INVERSE); // Use color invert

    if (bup())
    {
      currentSelection = (currentSelection + itemCount - 1) % itemCount;
    }
    if (bdw())
    {
      currentSelection = (currentSelection + 1) % itemCount;
    }

    display.display();
    display.clearDisplay();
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
  display.print(int(scd30.CO2));
  //
  display.setFont();
  display.setCursor(0, 4 + 20);
  display.print("PM2.5\nug/m3");

  display.setFont(&FreeSans12pt7b);
  display.setCursor(31, 18 + 20);
  display.print(int(pms.pm25));

  //
  display.setFont();
  display.setCursor(86, 48);
  display.print((float)((scd30.temperature + bmpTemp - 1.5) / 2.), 1); // hmmm looks like sensor heats up by 1.5 c (temp offset found in the esphome) to lazy to figure out nicer formula
  display.print("C");

  display.setCursor(86, 56);
  display.print(scd30.relative_humidity);
  display.print("%");

  display.setCursor(0, 48);
  display.print(bmpPressure / 133.322387415);
  display.setCursor(0, 56);

  display.print("mmHg");

  display.display();
  display.clearDisplay();
}
} // namespace
