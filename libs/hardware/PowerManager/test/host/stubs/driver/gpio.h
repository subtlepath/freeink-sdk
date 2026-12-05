#pragma once
#include <cstdint>

#include "../pads.h"

enum gpio_num_t : int {};
inline void gpio_hold_en(gpio_num_t pin) { pads::held[pin] = true; }
inline void gpio_hold_dis(gpio_num_t pin) {
  pads::held[pin] = false;
  pads::settle(pin);
}
inline void gpio_set_level(gpio_num_t pin, uint32_t level) {
  pads::outReg[pin] = level ? 1 : 0;
  pads::settle(pin);
}
inline void gpio_deep_sleep_hold_en() { pads::deepSleepHold = true; }
