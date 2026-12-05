#include <SDCardManager.h>

#include <cassert>
#include <cstdio>

// PowerManager::parkSdBusForSleep() holds a powered card's CS HIGH through deep
// sleep, and the hold outlasts the wake reset; begin() must let go of it before
// SdFat selects the card, and touch no other board's CS.
int main() {
  SDCardManager manager;
  auto& sd = BoardConfig::ACTIVE.sd;

  // The X4: card powered asleep (no enable), CS parked.
  sd.cs = 12;
  sd.powerEnable = -1;
  gpio_hold_en(12);
  assert(manager.begin());
  assert(!gpioHeld(12));

  // A gated rail is never parked, so its CS is not this code's to release: a hold
  // someone else left stays, and only the enable's own hold is let go.
  sd.powerEnable = 13;
  gpio_hold_en(12);
  gpio_hold_en(13);
  assert(!manager.begin());
  assert(gpioHeld(12) && !gpioHeld(13));

  std::puts("SD sleep park tests passed");
}
