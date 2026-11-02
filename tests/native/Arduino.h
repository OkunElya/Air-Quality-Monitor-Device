#pragma once
#include <stdint.h>

#define IRAM_ATTR
#define INPUT_PULLUP 2
#define CHANGE 3
#define OUTPUT 1
#define HIGH 1
#define F(text) text

uint32_t millis();
void pinMode(uint8_t pin, int mode);
int digitalRead(uint8_t pin);
void attachInterruptArg(uint8_t pin, void (*callback)(void *), void *arg, int mode);
void digitalWrite(uint8_t pin, int value);
void delay(uint32_t milliseconds);
struct TestESP { void restart(); };
extern TestESP ESP;
struct HardwareSerial {};
extern HardwareSerial Serial2;

struct TestSerial
{
  template <typename... Args> void printf(const char *, Args...) {}
  template <typename T> void print(T) {}
  template <typename T> void println(T) {}
};
extern TestSerial Serial;
