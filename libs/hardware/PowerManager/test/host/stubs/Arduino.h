#pragma once
#include <cstddef>
#include <cstdint>
#include <initializer_list>

#include "pads.h"

constexpr int HIGH = 1, LOW = 0, INPUT = 1, OUTPUT = 3, INPUT_PULLUP = 5, INPUT_PULLDOWN = 9;
#define RTC_NOINIT_ATTR
inline void pinMode(int pin, int mode) {
  pads::output[pin] = mode == OUTPUT;
  pads::settle(pin);
}
inline void digitalWrite(int pin, int value) {
  pads::outReg[pin] = value ? 1 : 0;
  pads::settle(pin);
}
inline int digitalRead(int pin) { return pads::level[pin] > 0 ? HIGH : LOW; }
inline void delay(unsigned long) {}
inline void delayMicroseconds(unsigned int) {}
inline unsigned long millis() { return 0; }
struct SerialStub {
  explicit operator bool() const { return false; }
  template <typename... Args>
  void printf(const char*, Args...) {}
};
inline SerialStub Serial;
