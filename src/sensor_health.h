#pragma once
#include <stdint.h>

struct SensorHealth
{
  bool sampled = false;
  bool readOk = false;
  uint32_t sampledAt = 0;

  void success(uint32_t now) { sampled = readOk = true; sampledAt = now; }
  void failure() { readOk = false; }
  bool fresh(uint32_t now, uint32_t maxAge) const
  {
    return sampled && readOk && now - sampledAt <= maxAge;
  }
};
