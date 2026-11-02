#include "button.hpp"
#include "config.h"

#include <Arduino.h>
#include <esp_timer.h>
#include <driver/gpio.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>

namespace {
struct Button
{
  uint8_t pin;
  esp_timer_handle_t timer = nullptr;
  QueueHandle_t events = nullptr;
  portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
  volatile int64_t lastEdge = 0;
  bool stableHigh = true;
  bool pressed = false;
  uint32_t pressedAt = 0;

  explicit Button(uint8_t buttonPin) : pin(buttonPin) {}
};

Button up(B_UP), center(B_CE), down(B_DW);

void debounceTimerCallback(void *arg)
{
  auto &button = *static_cast<Button *>(arg);
  // A newer edge may have arrived while this timer callback was queued.
  portENTER_CRITICAL(&button.mux);
  const int64_t remaining = BUTTON_DEBOUNCE_TIME * 1000 -
                            (esp_timer_get_time() - button.lastEdge);
  portEXIT_CRITICAL(&button.mux);
  if (remaining > 0)
  {
    // The ISR has already restarted the timer for the newer edge.
    return;
  }

  const bool high = gpio_get_level(static_cast<gpio_num_t>(button.pin));
  if (high == button.stableHigh) return;
  button.stableHigh = high;
  const uint32_t now = millis();
  if (!high)
  {
    button.pressedAt = now;
    button.pressed = true;
  }
  else if (button.pressed)
  {
    const uint32_t duration = now - button.pressedAt;
    button.pressed = false;
    if (duration >= BUTTON_DEBOUNCE_TIME)
      xQueueSend(button.events, &duration, 0);
  }
}

void IRAM_ATTR buttonIsr(void *arg)
{
  auto &button = *static_cast<Button *>(arg);
  portENTER_CRITICAL_ISR(&button.mux);
  button.lastEdge = esp_timer_get_time();
  portEXIT_CRITICAL_ISR(&button.mux);
  esp_timer_stop(button.timer);
  esp_timer_start_once(button.timer, BUTTON_DEBOUNCE_TIME * 1000);
}

bool setupButton(Button &button)
{
  button.events = xQueueCreate(8, sizeof(uint32_t));
  if (!button.events) return false;
  esp_timer_create_args_t args = {};
  args.callback = debounceTimerCallback;
  args.arg = &button;
  args.dispatch_method = ESP_TIMER_TASK;
  args.name = "buttonDebounce";
  const esp_err_t err = esp_timer_create(&args, &button.timer);
  if (err != ESP_OK)
  {
    Serial.printf("Button timer creation failed: %s\n", esp_err_to_name(err));
    vQueueDelete(button.events);
    button.events = nullptr;
    return false;
  }
  pinMode(button.pin, INPUT_PULLUP);
  // A button held at boot must be released before generating a press event.
  button.stableHigh = digitalRead(button.pin);
  attachInterruptArg(button.pin, buttonIsr, &button, CHANGE);
  return true;
}

uint32_t takePress(Button &button)
{
  uint32_t duration = 0;
  if (button.events) xQueueReceive(button.events, &duration, 0);
  return duration;
}
} // namespace

bool setupBtn() { return setupButton(up) && setupButton(center) && setupButton(down); }
uint32_t bup() { return takePress(up); }
uint32_t bce() { return takePress(center); }
uint32_t bdw() { return takePress(down); }
