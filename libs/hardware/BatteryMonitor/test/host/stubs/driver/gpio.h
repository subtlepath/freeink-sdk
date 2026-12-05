#pragma once
#include <cstdint>
// XteinkDetect's stub, plus gpio_set_level for the Picco's driveReleasingHold().
using gpio_num_t = int;
void gpio_hold_dis(gpio_num_t);
inline void gpio_hold_en(gpio_num_t) {}
inline void gpio_set_level(gpio_num_t, uint32_t) {}
