#include "control_protocol.h"
#include <cassert>
#include <cstdio>
#include <initializer_list>

int main()
{
  PendingCommand command;
  assert(!parseControlCommand(nullptr, 2, command));
  uint8_t payload[] = {1, 1, 0};
  assert(!parseControlCommand(payload, 0, command));
  assert(!parseControlCommand(payload, 1, command));
  assert(!parseControlCommand(payload, 3, command));
  for (uint8_t opcode : {1, 2})
  {
    payload[0] = opcode;
    for (unsigned value = 0; value < 256; ++value)
    {
      payload[1] = value;
      assert(parseControlCommand(payload, 2, command) == (value <= 1));
    }
  }
  payload[0] = 4;
  for (unsigned value = 0; value < 256; ++value)
  {
    payload[1] = value;
    assert(parseControlCommand(payload, 2, command) == (value <= 2));
  }
  payload[0] = 3;
  assert(!parseControlCommand(payload, 2, command));
  for (unsigned value = 0; value <= 65535; ++value)
  {
    payload[1] = value & 0xff;
    payload[2] = value >> 8;
    const bool valid = parseControlCommand(payload, 3, command);
    assert(valid == (value >= 400 && value <= 2000));
    if (valid) assert(command.value == value);
  }
  for (unsigned opcode = 0; opcode < 256; ++opcode)
  {
    if (opcode >= 1 && opcode <= 4) continue;
    payload[0] = opcode;
    assert(!parseControlCommand(payload, 2, command));
    assert(!parseControlCommand(payload, 3, command));
  }
  std::puts("Control protocol tests passed");
}
