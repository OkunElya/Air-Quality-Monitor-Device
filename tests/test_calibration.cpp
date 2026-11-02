#include "calibration_flow.h"
#include <cassert>
#include <cstdio>
#include <cstdint>
#include <initializer_list>

int main()
{
  using Phase = CalibrationFlow::Phase;
  using Action = CalibrationFlow::Action;
  CalibrationFlow flow;
  assert(!flow.active());
  flow.begin();
  assert(flow.step(0, 0, 50, 0) == Action::ToggleAutomatic);
  flow.step(0, 0, 0, 50);
  flow.step(0, 0, 50, 0);
  assert(flow.phase == Phase::Input);
  for (int i = 0; i < 4; ++i) flow.step(0, 50, 0, 0);
  flow.step(0, 0, 50, 0);
  for (int i = 0; i < 2; ++i) flow.step(0, 50, 0, 0);
  flow.step(0, 0, 50, 0);
  const uint32_t start = UINT32_MAX - 1000;
  flow.step(start, 0, 3100, 0);
  assert(flow.phase == Phase::Countdown && flow.reference == 420);
  // The caller can continue its normal loop throughout the rollover/countdown.
  for (uint32_t elapsed = 0; elapsed < 120000; elapsed += 100)
    assert(flow.step(start + elapsed, 0, 0, 0) == Action::None);
  assert(flow.step(start + 120000, 0, 0, 0) == Action::ApplyReference);
  assert(flow.step(start + 120001, 0, 0, 0) == Action::None);
  flow.step(start + 120100, 0, 50, 0);
  assert(flow.phase == Phase::Result);
  flow.step(start + 121000, 0, 50, 0);
  assert(flow.phase == Phase::Menu);
  flow.step(0, 0, 3100, 0);
  assert(!flow.active());

  flow.begin();
  flow.step(0, 50, 0, 0);
  flow.step(0, 0, 50, 0);
  flow.step(100, 3100, 0, 0);
  assert(flow.phase == Phase::Message);
  flow.step(1100, 0, 0, 0);
  assert(flow.phase == Phase::Menu);
  for (unsigned reference : {0u, 399u, 400u, 2000u, 2001u})
  {
    flow.begin();
    flow.step(0, 50, 0, 0);
    flow.step(0, 0, 50, 0);
    char input[8];
    std::snprintf(input, sizeof(input), "%u", reference);
    for (const char *digit = input; *digit; ++digit)
    {
      for (int i = 0; i < *digit - '0'; ++i) flow.step(0, 50, 0, 0);
      flow.step(0, 0, digit[1] ? 50 : 3100, 0);
    }
    const bool valid = reference >= 400 && reference <= 2000;
    assert(flow.phase == (valid ? Phase::Countdown : Phase::Message));
    if (valid) assert(flow.reference == reference);
    else assert(flow.step(120000, 0, 0, 0) != Action::ApplyReference);
  }
  std::puts("Calibration flow tests passed");
}
