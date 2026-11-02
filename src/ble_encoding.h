#pragma once
#include <array>
#include <cmath>
#include <stdint.h>

inline std::array<uint8_t, 2> littleEndian16(uint16_t value)
{
  return {{static_cast<uint8_t>(value), static_cast<uint8_t>(value >> 8)}};
}

inline std::array<uint8_t, 2> encodeTemperature(float celsius)
{
  // GATT 2A6E: signed hundredths; 0x8000 means unknown.
  if (!std::isfinite(celsius) || celsius < -273.15f || celsius > 327.67f)
    return littleEndian16(0x8000);
  return littleEndian16(static_cast<uint16_t>(static_cast<int16_t>(std::lround(celsius * 100))));
}

inline std::array<uint8_t, 2> encodeHumidity(float percent)
{
  // GATT 2A6F: unsigned hundredths; 0xFFFF means unknown.
  if (!std::isfinite(percent) || percent < 0 || percent > 100)
    return littleEndian16(0xffff);
  return littleEndian16(static_cast<uint16_t>(std::lround(percent * 100)));
}
