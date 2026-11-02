#include "button.hpp"
#include "config.h"
#include <Arduino.h>
#include <esp_timer.h>
#include <array>
#include <cassert>
#include <cstdio>
#include <limits>
#include <vector>

struct TestTimer
{
  esp_timer_create_args_t args;
  bool active = false;
  int64_t deadline = 0;
};
struct Interrupt { void (*callback)(void *) = nullptr; void *arg = nullptr; };
static std::array<Interrupt, 40> interrupts;
static std::array<int, 40> levels;
static std::vector<TestTimer *> timers;
static int64_t now = 0;
TestSerial Serial;

uint32_t millis() { return static_cast<uint32_t>(now / 1000); }
int64_t esp_timer_get_time() { return now; }
void pinMode(uint8_t, int) {}
int digitalRead(uint8_t pin) { return levels.at(pin); }
int gpio_get_level(int pin) { return levels.at(pin); }
void attachInterruptArg(uint8_t pin, void (*callback)(void *), void *arg, int)
{
  interrupts.at(pin).callback = callback;
  interrupts.at(pin).arg = arg;
}
esp_err_t esp_timer_create(const esp_timer_create_args_t *args, esp_timer_handle_t *out)
{
  *out = new TestTimer;
  (*out)->args = *args;
  timers.push_back(*out);
  return ESP_OK;
}
esp_err_t esp_timer_stop(esp_timer_handle_t timer)
{
  const bool active = timer->active;
  timer->active = false;
  return active ? ESP_OK : ESP_ERR_INVALID_STATE;
}
esp_err_t esp_timer_start_once(esp_timer_handle_t timer, uint64_t timeout)
{
  if (timer->active) return ESP_ERR_INVALID_STATE;
  timer->deadline = now + timeout;
  timer->active = true;
  return ESP_OK;
}
const char *esp_err_to_name(esp_err_t) { return "test error"; }

static void advance(uint64_t milliseconds)
{
  const int64_t end = now + milliseconds * 1000;
  while (true)
  {
    TestTimer *next = nullptr;
    for (auto *timer : timers)
      if (timer->active && timer->deadline <= end &&
          (!next || timer->deadline < next->deadline)) next = timer;
    if (!next) break;
    now = next->deadline;
    next->active = false;
    next->args.callback(next->args.arg);
  }
  now = end;
}

static void edge(uint8_t pin, int level)
{
  levels.at(pin) = level;
  const auto &irq = interrupts.at(pin);
  assert(irq.callback);
  irq.callback(irq.arg);
}

int main()
{
  levels.fill(1);
  levels[B_DW] = 0; // Held at boot: release alone must not generate an event.
  assert(setupBtn());
  edge(B_DW, 1);
  advance(25);
  assert(bdw() == 0);

  // Press and release bounce; one duration measured between stable edges.
  edge(B_UP, 0);
  advance(5);
  edge(B_UP, 1);
  advance(5);
  edge(B_UP, 0);
  advance(100);
  assert(bup() == 0); // No event while held.
  edge(B_UP, 1);
  advance(5);
  edge(B_UP, 0);
  advance(5);
  edge(B_UP, 1);
  advance(25);
  assert(bup() == 110);
  assert(bup() == 0); // Consumed once.

  // A pulse shorter than debounce is ignored.
  edge(B_UP, 0);
  advance(5);
  edge(B_UP, 1);
  advance(25);
  assert(bup() == 0);

  // Independent buttons, long presses and events recorded while the loop is busy.
  edge(B_CE, 0);
  edge(B_DW, 0);
  advance(1500);
  edge(B_CE, 1);
  edge(B_DW, 1);
  advance(1000);
  assert(bce() == 1500);
  assert(bdw() == 1500);
  assert(bce() == 0 && bdw() == 0);

  // A stale timer callback must not accept an edge before its debounce deadline.
  edge(B_UP, 0);
  advance(5);
  edge(B_UP, 1);
  advance(5);
  timers[0]->args.callback(timers[0]->args.arg);
  advance(25);
  assert(bup() == 0);

  // Multiple completed clicks remain queued until the UI consumes them.
  for (int i = 0; i < 2; ++i)
  {
    edge(B_UP, 0);
    advance(100);
    edge(B_UP, 1);
    advance(100);
  }
  assert(bup() == 100 && bup() == 100 && bup() == 0);

  // Duration calculation survives the 32-bit millis() rollover.
  now = (static_cast<int64_t>(std::numeric_limits<uint32_t>::max()) - 50) * 1000;
  edge(B_CE, 0);
  advance(200);
  edge(B_CE, 1);
  advance(25);
  assert(bce() == 200);

  std::puts("Button tests passed");
}
