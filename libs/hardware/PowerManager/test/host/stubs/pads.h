#pragma once
// A model of the chip's GPIO pads. Each pad shows its output register while it
// is an output, floats (-1) as an input, and freezes while gpio_hold_en() holds
// it. A chip reset (deep-sleep wake) puts the registers back to input/0 but
// keeps the holds, which live in the RTC domain. Every change a pad shows is
// kept, so a test can see a latch dip.
#include <vector>

namespace pads {
constexpr int N = 49;
inline int outReg[N] = {};
inline bool output[N] = {};
inline bool held[N] = {};
inline int level[N];  // what the pad shows: 0, 1, or -1 (floating)
inline std::vector<int> history[N];
inline bool deepSleepHold = false;

inline void settle(int p) {
  if (held[p]) return;
  const int v = output[p] ? outReg[p] : -1;
  if (v == level[p]) return;
  level[p] = v;
  history[p].push_back(v);
}
inline void powerOn() {
  for (int p = 0; p < N; ++p) {
    outReg[p] = 0;
    output[p] = false;
    held[p] = false;
    level[p] = -1;
    history[p].clear();
  }
}
inline void wakeReset() {
  for (int p = 0; p < N; ++p) {
    outReg[p] = 0;
    output[p] = false;
    settle(p);
  }
}
}  // namespace pads
