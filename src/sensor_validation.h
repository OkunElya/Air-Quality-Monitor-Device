#pragma once
#include <stdint.h>

inline bool validCalibrationReference(uint32_t ppm)
{
  return ppm >= 400 && ppm <= 2000;
}
