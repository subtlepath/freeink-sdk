#include <BoardConfig.h>
#include <PowerManager.h>

#include <cassert>
#include <cstdio>

// The sleep holds against a model of the pads (stubs/pads.h): what each pin shows
// from going to sleep until the wake path has driven it again.
using freeink::PowerManager;

namespace {
void assertNothingHeld() {
  for (int p = 0; p < pads::N; ++p) assert(!pads::held[p]);
}
}  // namespace

int main() {
#if FREEINK_DEVICE_X4
  // An X4 awake: its battery latch (GPIO13) asserted, the card's CS (GPIO12)
  // deselected by SdFat.
  pads::powerOn();
  BoardConfig::holdPowerRails();
  pinMode(12, OUTPUT);
  digitalWrite(12, HIGH);
  assert(pads::level[13] == HIGH && !pads::held[13] && pads::level[12] == HIGH);
  const size_t latchChanges = pads::history[13].size(), csChanges = pads::history[12].size();

  PowerManager::holdPowerLatchesForSleep();
  PowerManager::parkSdBusForSleep();
  assert(pads::held[13] && pads::level[13] == HIGH);
  assert(pads::held[12] && pads::level[12] == HIGH);
  PowerManager::holdPowerLatchesForSleep();  // twice is harmless
  PowerManager::parkSdBusForSleep();
  assert(pads::held[13] && pads::held[12]);

  // The wake resets every register, but the holds keep both pads HIGH until the
  // wake path drives them HIGH itself and lets go.
  pads::wakeReset();
  assert(pads::level[13] == HIGH && pads::level[12] == HIGH);
  BoardConfig::holdPowerRails();
  assert(!pads::held[13] && pads::level[13] == HIGH);
  BoardConfig::releaseSdRail();
  assert(!pads::held[12] && pads::level[12] == HIGH);
  // Neither pad showed anything but HIGH from going to sleep until now: no dip.
  assert(pads::history[13].size() == latchChanges && pads::history[12].size() == csChanges);

  // The X3 has no latch, and gates its card's rail (GPIO13), so neither applies.
  for (const auto board : {BoardConfig::Board::XteinkX3, BoardConfig::Board::XteinkX3Uc8279}) {
    BoardConfig::ACTIVE = BoardConfig::XTEINK_X4;
    assert(BoardConfig::selectDevice(board));
    assert(!BoardConfig::sdCsParkedInSleep());
    pads::powerOn();
    PowerManager::holdPowerLatchesForSleep();
    PowerManager::parkSdBusForSleep();
    assertNothingHeld();
  }
  std::puts("X4/X3 sleep holds: passed");
#endif

#if FREEINK_DEVICE_X4PRO || FREEINK_DEVICE_X4CLASSIC
  // SDMMC cards on gated rails: never parked. latch0 is GPIO1, the peripheral rail.
  for (const auto board : {BoardConfig::Board::XteinkX4Pro, BoardConfig::Board::XteinkX4Classic}) {
    assert(BoardConfig::selectDevice(board));
    assert(!BoardConfig::sdCsParkedInSleep());
    pads::powerOn();
    PowerManager::parkSdBusForSleep();
    assertNothingHeld();
    BoardConfig::holdPowerRails();
    PowerManager::holdPowerLatchesForSleep();
    assert(pads::held[1] && pads::level[1] == HIGH);
    const size_t railChanges = pads::history[1].size();
    pads::wakeReset();
    BoardConfig::holdPowerRails();
    assert(!pads::held[1] && pads::level[1] == HIGH && pads::history[1].size() == railChanges);
  }
  std::puts("X4 Pro/X4 Classic sleep holds: passed");
#endif
}
