#pragma once
#include <stdint.h>

#define IRAM_ATTR
#define INPUT_PULLUP 2
#define CHANGE 3

uint32_t millis();
void pinMode(uint8_t pin, int mode);
int digitalRead(uint8_t pin);
void attachInterruptArg(uint8_t pin, void (*callback)(void *), void *arg, int mode);

struct TestSerial
{
  template <typename... Args> void printf(const char *, Args...) {}
};
extern TestSerial Serial;
