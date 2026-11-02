#pragma once
#include <stdint.h>
#include "sensor_validation.h"

// One bounded step per display update; all times use rollover-safe subtraction.
class CalibrationFlow
{
public:
  enum class Phase { Inactive, Menu, Input, Countdown, Result, Message };
  enum class Action { None, ToggleAutomatic, ApplyReference };
  Phase phase = Phase::Inactive;
  unsigned selection = 0;
  unsigned prefix = 0;
  unsigned digit = 0;
  unsigned digits = 0;
  uint16_t reference = 0;
  uint32_t started = 0;
  const char *message = "";

  bool active() const { return phase != Phase::Inactive; }
  void begin() { *this = CalibrationFlow(); phase = Phase::Menu; }
  void showMessage(const char *text, uint32_t now)
  {
    message = text;
    started = now;
    phase = Phase::Message;
  }
  Action step(uint32_t now, uint32_t up, uint32_t center, uint32_t down)
  {
    switch (phase)
    {
    case Phase::Menu:
      if (center > 3000) phase = Phase::Inactive;
      else if (center)
      {
        if (selection == 0) return Action::ToggleAutomatic;
        prefix = digit = digits = 0;
        phase = Phase::Input;
      }
      else if (up || down) selection = 1 - selection;
      break;
    case Phase::Input:
      if (up > 3000 || down > 3000) showMessage("Canceled!", now);
      else
      {
        if (up) digit = (digit + 1) % 10;
        if (down) digit = (digit + 9) % 10;
        if (center)
        {
          const unsigned value = prefix * 10 + digit;
          if (value > 2000 || digits >= 4 ||
              (center > 3000 && !validCalibrationReference(value)))
            showMessage("Bad number for ref!", now);
          else if (center > 3000)
          {
            reference = value;
            started = now;
            phase = Phase::Countdown;
          }
          else
          {
            prefix = value;
            digit = 0;
            ++digits;
          }
        }
      }
      break;
    case Phase::Countdown:
      if (now - started >= 120000)
      {
        phase = Phase::Result; // Apply exactly once, even if later ticks are delayed.
        started = now;
        return Action::ApplyReference;
      }
      break;
    case Phase::Result:
      if (now - started >= 1000 && center) phase = Phase::Menu;
      break;
    case Phase::Message:
      if (now - started >= 1000) phase = Phase::Menu;
      break;
    case Phase::Inactive:
      break;
    }
    return Action::None;
  }
};
