#pragma once
#include <cstdint>
enum esp_deepsleep_gpio_wake_up_mode_t { ESP_GPIO_WAKEUP_GPIO_LOW, ESP_GPIO_WAKEUP_GPIO_HIGH };
inline void esp_deep_sleep_enable_gpio_wakeup(uint64_t, esp_deepsleep_gpio_wake_up_mode_t) {}
inline void esp_sleep_config_gpio_isolate() {}
inline void esp_deep_sleep_start() {}
inline int esp_sleep_get_wakeup_cause() { return 0; }
