#pragma once
#include <stdint.h>

using esp_err_t = int;
constexpr esp_err_t ESP_OK = 0;
constexpr esp_err_t ESP_ERR_INVALID_STATE = 1;
constexpr int ESP_TIMER_TASK = 0;

struct TestTimer;
using esp_timer_handle_t = TestTimer *;
struct esp_timer_create_args_t
{
  void (*callback)(void *);
  void *arg;
  int dispatch_method;
  const char *name;
};

int64_t esp_timer_get_time();
esp_err_t esp_timer_create(const esp_timer_create_args_t *, esp_timer_handle_t *);
esp_err_t esp_timer_stop(esp_timer_handle_t timer);
esp_err_t esp_timer_start_once(esp_timer_handle_t timer, uint64_t timeout);
const char *esp_err_to_name(esp_err_t error);
