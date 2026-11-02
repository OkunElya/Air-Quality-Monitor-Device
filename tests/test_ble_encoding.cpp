#include "ble_encoding.h"
#include <cassert>
#include <cstdio>
#include <limits>

static void check(std::array<uint8_t, 2> bytes, unsigned low, unsigned high)
{
  assert(bytes[0] == low && bytes[1] == high);
}

int main()
{
  check(encodeTemperature(23.456f), 0x2a, 0x09); // 2346, rounded once.
  check(encodeTemperature(-12.34f), 0x2e, 0xfb);
  check(encodeTemperature(327.67f), 0xff, 0x7f);
  check(encodeTemperature(-273.15f), 0x4d, 0x95);
  check(encodeTemperature(400), 0, 0x80);
  check(encodeTemperature(std::numeric_limits<float>::quiet_NaN()), 0, 0x80);
  check(encodeTemperature(std::numeric_limits<float>::infinity()), 0, 0x80);
  check(encodeHumidity(45.678f), 0xd8, 0x11);
  check(encodeHumidity(100), 0x10, 0x27);
  check(encodeHumidity(0), 0, 0);
  check(encodeHumidity(-1), 0xff, 0xff);
  check(encodeHumidity(101), 0xff, 0xff);
  check(encodeHumidity(std::numeric_limits<float>::quiet_NaN()), 0xff, 0xff);
  std::puts("BLE encoding tests passed");
}
