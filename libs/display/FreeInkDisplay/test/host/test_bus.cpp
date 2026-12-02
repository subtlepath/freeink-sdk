#include <cassert>
#include <cstdio>
#include <memory>

#include "EpdBus.h"

// Supply board escape hatches for hosts without ELF weak-reference semantics.
extern "C" void freeink_board_epd_power(bool) {}
extern "C" void freeink_board_epd_reset(bool) {}

using freeink::BusyPolarity;
using freeink::EpdBus;
static unsigned begins, ends, slices;
static void beginWait() { ++begins; }
static void endWait() { ++ends; }
static bool slice(int8_t pin, uint8_t level) {
  assert(pin == 5 && level == busyLevel);
  ++slices;
  delay(1);
  return true;
}
static void schedule(uint64_t start, uint64_t end, int level = LOW) {
  nowUs = 0;
  busyStartUs = start;
  busyEndUs = end;
  busyLevel = level;
  token = false;
  begins = ends = slices = 0;
}

static void checkTransfers(EpdBus& bus) {
  // Cover short commands, X3 LUTs, X3/X4 rows, staging boundaries, and full
  // size lengths in each residue class. End each source exactly at allocation end.
  for (unsigned offset = 0; offset < 4; ++offset) {
    for (uint16_t len : {0, 1, 2, 3, 4, 42, 49, 96, 97, 98, 99, 100, 127, 128, 129, 130, 131, 65535}) {
      auto bytes = std::make_unique<uint8_t[]>(offset + len);
      uint8_t* payload = bytes.get() + offset;
      for (unsigned i = 0; i < len; ++i) payload[i] = (i * 11 + (i >> 7)) & 0xFF;
      const std::vector<uint8_t> expected(payload, payload + len);
      SPI.wire.clear();
      bus.cmdData(0x20, payload, len);
      bus.data(payload, len);
      assert(SPI.wire.size() == 2);
      assert(SPI.wire[0].commands == std::vector<uint8_t>{0x20});
      assert(SPI.wire[0].data == expected && SPI.wire[1].data == expected);
    }
  }

  constexpr uint16_t rows = 528, stride = 99;
  std::vector<uint8_t> plane(rows * stride);
  for (unsigned y = 0; y < rows; ++y) {
    for (unsigned x = 0; x < stride; ++x) plane[y * stride + x] = (y * 19 + (y >> 8) + x * 7) & 0xFF;
  }
  for (uint8_t command : {0x10, 0x13}) {
    SPI.wire.clear();
    bus.sendPlaneFlipped(command, plane.data(), rows, stride);
    bus.sendPlaneFlippedInverted(command, plane.data(), rows, stride);
    bus.fillPlane(command, 0xFF, rows, stride);
    assert(SPI.wire.size() == 6);
    for (unsigned transfer = 0; transfer < 3; ++transfer) {
      assert(SPI.wire[transfer * 2].commands == std::vector<uint8_t>{command});
      assert(SPI.wire[transfer * 2].data.empty());
      const auto& wire = SPI.wire[transfer * 2 + 1].data;
      assert(wire.size() == 52272);
      for (unsigned y = 0; y < rows; ++y) {
        for (unsigned x = 0; x < stride; ++x) {
          const uint8_t original = plane[(rows - 1 - y) * stride + x];
          const uint8_t expected = transfer == 0 ? original : transfer == 1 ? original ^ 0xFF : 0xFF;
          assert(wire[y * stride + x] == expected);
        }
      }
    }
  }
}

int main(int argc, char** argv) {
  assert(argc == 2);
  const bool hooked = !strcmp(argv[1], "hook");
  const bool fallback = !strcmp(argv[1], "fallback");
  allocateSemaphore = !fallback;
  EpdBus bus;
  bus.begin({0, 1, 2, 3, 4, 5}, 20000000, BusyPolarity::ActiveLowReady);
  assert(busyMode == INPUT_PULLUP);
  bus.setBusyWaitHooks(beginWait, endWait);
  if (hooked) bus.setBusyWaitSliceHook(slice);
  checkTransfers(bus);

  schedule(0, 0);
  assert(!bus.isBusy());
  bus.waitBusy();
  assert(millis() == 1 && begins == 0 && ends == 0);
  // Other active-low boards retain their assertion grace.
  schedule(0, 0);
  bus.waitBusy(BusyPolarity::ActiveLow);
  assert(millis() == 100);

  // Catch a BUSY assertion after the command but within its settling guard.
  schedule(500, 45000);
  bus.waitBusy();
  assert(nowUs >= 45000 && nowUs <= 55000);
  assert(begins == 1 && ends == 1);
  assert(!hooked || slices > 0);
  schedule(0, 45000);
  assert(bus.isBusy());
  bus.waitBusy();
  assert(!bus.isBusy() && begins == ends);

  // A stuck controller still has the existing bounded wait and balanced hooks.
  schedule(0, UINT64_MAX);
  bus.waitBusy();
  assert(millis() > 30000 && millis() <= 30011);
  assert(begins == 1 && ends == 1);

  // Refresh assertion is deliberately later than the command settling guard.
  // ISR, hooked polling, and semaphore-allocation fallback must all wait for it.
  schedule(5000, 85000);
  bus.waitRefreshComplete();
  assert(nowUs >= 85000 && nowUs <= 95000);
  assert(begins == 1 && ends == 1 && isr == nullptr);
  assert(!hooked || slices > 0);
  schedule(0, UINT64_MAX);
  bus.waitRefreshComplete();
  assert(millis() >= 30000 && millis() <= 30010);
  assert(begins == 1 && ends == 1 && isr == nullptr);
  schedule(0, 0);
  bus.waitRefreshComplete();
  assert(millis() == (hooked || fallback ? 100 : 20));
  assert(begins == 0 && ends == 0 && isr == nullptr);

  // SSD1677's electrical polarity and immediate ready behavior are unchanged.
  bus.begin({0, 1, 2, 3, 4, 5}, 20000000, BusyPolarity::ActiveHigh);
  assert(busyMode == INPUT);
  schedule(0, 0, HIGH);
  bus.waitBusy();
  assert(millis() == 0 && !bus.isBusy());
  schedule(0, 45000, HIGH);
  assert(bus.isBusy());
  bus.waitBusy();
  assert(millis() == 45 && begins == 1 && ends == 1);

  bus.begin({0, 1, 2, 3, 4, 5}, 16000000, BusyPolarity::X3TwoPhase);
  schedule(5000, 45000);
  assert(bus.waitBusy() && millis() == 45);
  schedule(0, 0);
  assert(!bus.waitBusy() && millis() == 1001);
  schedule(0, 0);
  assert(bus.waitBusy(nullptr, false) && millis() == 1001);
  schedule(0, UINT64_MAX);
  assert(!bus.waitBusy(nullptr, false) && millis() >= 30000);
  schedule(0, 45000);
  assert(bus.waitRefreshComplete(nullptr, true) && millis() == 45);
  schedule(0, 0);
  assert(bus.waitRefreshComplete(nullptr, true) && millis() == 0);
  schedule(0, UINT64_MAX);
  assert(!bus.waitRefreshComplete(nullptr, true) && millis() >= 30000);
  assert(begins == 1 && ends == 1 && isr == nullptr);
  std::printf("PASS: production bus transfers and command/refresh waits (%s)\n", argv[1]);
}
