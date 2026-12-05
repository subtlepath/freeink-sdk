#pragma once
// Arduino surface for the async polling test. The input task runs on a real thread, so every level
// it reads is atomic. analogRead() counts passes (the X4 ladder reads pin 1, then pin 2, once per
// pass) and can hold a pass inside pin 1's read until the test lets it through.
#include <atomic>
#include <chrono>
#include <climits>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <initializer_list>
#include <thread>
#define IRAM_ATTR
constexpr int HIGH = 1, LOW = 0, INPUT = 1, OUTPUT = 3, INPUT_PULLUP = 5, INPUT_PULLDOWN = 6, FALLING = 2,
              ADC_11db = 3, OUTPUT_OPEN_DRAIN = 0x13;
inline std::atomic<unsigned long> fakeNow{1000};
inline std::atomic<int> gpioLevels[49];
inline std::atomic<int> adcValues[49];
inline std::atomic<unsigned> passStarts{0};  // pin 1 reads
inline std::atomic<unsigned> callEpoch{0};   // set by the test before a pollNow()
inline std::atomic<unsigned> passEpoch{0};   // callEpoch when the current pass began
inline std::atomic<unsigned> epochPassEnds{0};  // pin 2 reads in passes begun in callEpoch
inline std::atomic<bool> adcGateOpen{true};
inline std::atomic<int> adcGateTokens{0};  // passes let through a closed gate
inline std::atomic<bool> adcHeld{false};   // a pass is waiting at the gate
inline void pinMode(int, int) {}
inline void digitalWrite(int p, int v) { gpioLevels[p] = v; }
inline int digitalRead(int p) { return gpioLevels[p]; }
inline void delay(unsigned long n) { fakeNow += n; }
inline void delayMicroseconds(unsigned int) {}
inline unsigned long millis() { return fakeNow; }
inline void analogSetAttenuation(int) {}
inline int analogReadMilliVolts(int) { return 3300; }
inline int analogRead(int p) {
  if (p == 1) {
    ++passStarts;
    passEpoch = callEpoch.load();
    while (!adcGateOpen) {
      if (adcGateTokens > 0) {
        --adcGateTokens;
        break;
      }
      adcHeld = true;
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    adcHeld = false;
  } else if (p == 2 && passEpoch == callEpoch) {
    ++epochPassEnds;
  }
  return adcValues[p];
}
inline int digitalPinToInterrupt(int p) { return p; }
inline void attachInterrupt(int, void (*)(), int) {}
inline void detachInterrupt(int) {}
struct SerialStub {
  explicit operator bool() const { return false; }
};
inline SerialStub Serial;
