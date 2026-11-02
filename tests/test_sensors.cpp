#include "sensors.h"
#include "config.h"
#include <cassert>
#include <cstdio>
#include <string>

TestSerial Serial;
HardwareSerial Serial2;
TestESP ESP;
static uint32_t now = 0;
static std::string screen;
struct Restart {};
uint32_t millis() { return now; }
void delay(uint32_t ms) { now += ms; }
void pinMode(uint8_t, int) {}
void digitalWrite(uint8_t, int) {}
void TestESP::restart() { throw Restart(); }
void simpleTextDisp(const char *text) { screen = text; }
void showProgress(const char *, int, int) {}

int main()
{
  // Transient detection failures recover within the bounded retry window.
  bmp.failures = 2;
  scd30.failures = 1;
  scd30.intervalFailures = 2;
  setupSensors();
  assert(bmp.attempts == 3 && scd30.attempts == 2);
  assert(scd30.intervalAttempts == 3);
  assert(scd30.interval == SCD_MEASUREMENT_INTERVAL);
  assert(scd30.altitude == 0); // No pressure-derived altitude is written.

  bmp.attempts = 0;
  bmp.failures = 10;
  const uint32_t before = now;
  try { setupSensors(); assert(false); }
  catch (const Restart &) {}
  assert(bmp.attempts == 3);
  assert(now - before == 30500); // Two short retry waits, then reboot backoff.
  assert(screen == "BMP init failed!");
  std::puts("Sensor recovery tests passed");
}
