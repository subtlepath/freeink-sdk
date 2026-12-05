#pragma once
using gpio_num_t = int;
// Pads held by gpio_hold_en(), one bit per GPIO: a held pad ignores writes.
inline unsigned long long heldPins = 0;
inline bool gpioHeld(int pin) { return pin >= 0 && ((heldPins >> pin) & 1) != 0; }
inline void gpio_hold_en(gpio_num_t pin) { heldPins |= 1ULL << pin; }
inline void gpio_hold_dis(gpio_num_t pin) { heldPins &= ~(1ULL << pin); }
constexpr int GPIO_MODE_INPUT = 0;
inline unsigned floatedPins = 0;
inline void gpio_set_direction(gpio_num_t, int) { ++floatedPins; }
inline void gpio_pullup_dis(gpio_num_t) {}
inline void gpio_pulldown_dis(gpio_num_t) {}
