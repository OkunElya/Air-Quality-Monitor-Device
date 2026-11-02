#pragma once
#include <stdint.h>

// Adapted from Hardly-Working/code/src/button.hpp: restart a one-shot
// debounce timer on every edge, then record a stable press/release pair.
bool setupBtn();
uint32_t bup();
uint32_t bce();
uint32_t bdw();
