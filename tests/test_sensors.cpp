#include "sensors.h"
#include "config.h"
#include "sensor_health.h"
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
  assert(sensorDataStatus() == 0); // Initialization alone is not a sample.
  updateSensors();
  assert(sensorDataStatus() == 7);
  scd30.readable = false;
  pms.nextStatus = SerialPM::ERROR_MSG_CKSUM;
  now += 11000;
  updateSensors();
  assert(sensorDataStatus() == 1); // BMP remains usable during other failures.
  bmp.pressure = -1;
  now += 2100;
  updateSensors();
  assert(sensorDataStatus() == 0);
  assert(bmpPressure == 101325); // Failed readings never replace a good sample.
  bmp.pressure = 101325;
  scd30.readable = true;
  pms.nextStatus = SerialPM::OK;
  now += 11000;
  updateSensors();
  assert(sensorDataStatus() == 7);
  scd30.available = false;
  now += 45001;
  updateSensors();
  assert(!scdDataValid()); // Sensor stops declaring new data without a read error.
  scd30.available = true;
  now += 1100;
  updateSensors();
  assert(scdDataValid());

  SensorHealth rollover;
  rollover.success(UINT32_MAX - 10);
  assert(rollover.fresh(9, 20));
  assert(!rollover.fresh(10, 20));
  rollover.failure();
  assert(!rollover.fresh(0, 100));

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
