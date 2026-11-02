#pragma once
#include <stddef.h>
#include <stdint.h>
#include "sensor_validation.h"

enum class ControlCommand : uint8_t
{
  DisplayAlwaysOn = 1,
  AutoCalibration = 2,
  ForceCalibration = 3,
  DisplayMenu = 4
};

enum class ControlResult : uint8_t
{
  Ok = 0,
  InvalidCommand = 1,
  AuthenticationFailed = 2,
  Busy = 3,
  SensorError = 4,
  Disabled = 5
};

struct PendingCommand
{
  ControlCommand command;
  uint16_t value;
};

inline bool parseControlCommand(const uint8_t *payload, size_t length, PendingCommand &out)
{
  if (!payload || length < 2) return false;
  out.command = static_cast<ControlCommand>(payload[0]);
  out.value = payload[1];
  switch (out.command)
  {
  case ControlCommand::DisplayAlwaysOn:
  case ControlCommand::AutoCalibration:
    return length == 2 && out.value <= 1;
  case ControlCommand::DisplayMenu:
    return length == 2 && out.value <= 2;
  case ControlCommand::ForceCalibration:
    if (length != 3) return false;
    out.value |= static_cast<uint16_t>(payload[2]) << 8;
    return validCalibrationReference(out.value);
  default:
    return false;
  }
}
