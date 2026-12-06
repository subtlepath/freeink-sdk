#pragma once
#include <cstdint>
#include "fake.h"
class InputManager {
 public:
  static constexpr uint8_t BTN_BACK = 0, BTN_CONFIRM = 1, BTN_LEFT = 2, BTN_RIGHT = 3, BTN_UP = 4, BTN_DOWN = 5, BTN_POWER = 6;
  void begin() {}
  void update() {}
  bool isPressed(uint8_t b) const { return fake::world().held.count(b) > 0; }
};
