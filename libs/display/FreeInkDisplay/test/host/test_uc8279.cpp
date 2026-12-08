#include <cassert>
#include <iostream>
#include <vector>
#include "driver/Uc8279Driver.h"
#include "lut/Uc8279X3Luts.h"

int main() {
  using namespace freeink;
  // V6.5.5 includes the control tail of the fifth group even with zero drive durations.
  for (const auto& row : kUc8279X3_Xth4) {
    assert(row[28] == 1 && row[33] == 1 && row[34] == 1);
    for (unsigned i = 29; i < 33; ++i) assert(row[i] == 0);
  }
  constexpr size_t n = 792 / 8 * 528;
  EpdBus bus;
  Uc8279Driver driver;
  std::vector<uint8_t> bw(n, 0x88), lsb(n, 0xAA), msb(n, 0xCC);
  assert(driver.grayscaleCapabilities(GrayscaleMode::Absolute).supported());
  assert(driver.grayscaleCapabilities().stripUploads && !driver.grayscaleCapabilities().asyncBase);
  driver.begin(bus);
  driver.displayGrayscaleBase(bus, bw.data(), RefreshMode::Half, false);
  driver.copyGrayscaleLsb(bus, lsb.data());
  driver.copyGrayscaleMsb(bus, msb.data());
  // Inputs are passed unchanged regardless of gray-pixel coverage.
  assert(bus.oldPlane == lsb && bus.newPlane == msb);
  driver.displayGray(bus, bw.data(), false, nullptr, false);
  assert(bus.rawRegisters == std::vector<uint8_t>({0x20, 0x23, 0x22, 0x21, 0x24}));
  assert(bus.lastBank == std::vector<uint8_t>(kUc8279X3_XtfAa[0], kUc8279X3_XtfAa[0] + 49));

  for (bool turnOff : {false, true}) {
    driver.displayGrayscaleBase(bus, bw.data(), RefreshMode::Half, false);
    driver.copyGrayscaleLsb(bus, lsb.data());
    driver.copyGrayscaleMsb(bus, msb.data());
    driver.displayGray(bus, bw.data(), turnOff, nullptr, true);
    assert(bus.rawRegisters == std::vector<uint8_t>({0x20, 0x24, 0x22, 0x23, 0x21}));
    assert(bus.lastBank == std::vector<uint8_t>(kUc8279X3_Xth4[0], kUc8279X3_Xth4[0] + 49));
    // Cleanup must not clear the required physical rebase after an absolute pass.
    driver.cleanupGrayscaleBuffers(bus, bw.data());
    driver.display(bus, bw.data(), nullptr, RefreshMode::Fast, true);
    assert(bus.oldPlane == bw && bus.newPlane == bw);
    assert(bus.lastBwBank == std::vector<uint8_t>(kUc8279X3_BwGc[0]+1, kUc8279X3_BwGc[0]+43));
  }
  for (auto fallback : {RefreshMode::Half, RefreshMode::Fast}) {
    const auto before = bus.refreshes;
    driver.beginGrayscale(bus, bw.data(), GrayscaleMode::Direct, fallback, false);
    driver.copyGrayscaleLsb(bus, lsb.data());
    driver.copyGrayscaleMsb(bus, msb.data());
    assert(bus.refreshes == before);
    assert(bus.oldPlane == lsb && bus.newPlane == msb);
    driver.displayGray(bus, bw.data(), false, nullptr, true);
    assert(bus.refreshes == before + 1);
    assert(bus.lastBank == std::vector<uint8_t>(kUc8279X3_Xth4[0], kUc8279X3_Xth4[0] + 49));
    driver.cleanupGrayscaleBuffers(bus, bw.data());
    driver.display(bus, bw.data(), nullptr, RefreshMode::Fast, true);
    assert(bus.oldPlane == bw && bus.newPlane == bw);
  }
  driver.deepSleep(bus);
  driver.begin(bus);
  bus.commands.clear();
  assert(driver.displayStart(bus, bw.data(), nullptr, RefreshMode::Fast, false));
  assert(bus.newPlane == bw && bus.inWindow);
  for (size_t i = 0; i < n; ++i) assert(bus.oldPlane[i] == (bw[i] ^ 0xFF));
  const std::vector<unsigned> paint = {0x91, 0x90, 0x10, 0x11, 0x13, 0x11, 0x50,
                                       0x20, 0x21, 0x22, 0x23, 0x24, 0x04, 0x12};
  assert(bus.commands == paint);
  bus.commands.clear();
  driver.displayFinish(bus, bw.data());
  assert(bus.oldPlane == bw && bus.newPlane == bw);
  assert(bus.commands == (std::vector<unsigned>{0x100, 0x50, 0x10, 0x11, 0x92}) && !bus.inWindow);

  // The second B/W paint still uses GC but relies on the now-valid OLD plane.
  const auto oldWrites = bus.oldPlaneWrites;
  assert(driver.displayStart(bus, msb.data(), nullptr, RefreshMode::Fast, false));
  assert(bus.oldPlane == bw && bus.oldPlaneWrites == oldWrites);
  driver.displayFinish(bus, msb.data());
  assert(bus.oldPlane == msb);
  // V6.3.27 scheduled GC writes the visible window, leaves it for DRF,
  // then re-enters the cached window to sync OLD after completion.
  bus.expectWindowAtRefresh = false;
  bus.commands.clear();
  assert(driver.displayStart(bus, lsb.data(), nullptr, RefreshMode::StockClean, false));
  assert(bus.commands == (std::vector<unsigned>{0x91,0x90,0x13,0x92,0x50,0x20,0x21,0x22,0x23,0x24,0x12}));
  assert(bus.oldPlane == msb && bus.newPlane == lsb && bus.cdi == 0xD7);
  for (int i = 0; i < 5; ++i)
    assert(bus.bwLut[i] == std::vector<uint8_t>(kUc8279X3_BwGc[i]+1, kUc8279X3_BwGc[i]+43));
  bus.commands.clear();
  driver.displayFinish(bus, lsb.data());
  assert(bus.commands == (std::vector<unsigned>{0x100,0x91,0x10,0x92}));
  assert(bus.oldPlane == lsb && !bus.inWindow);
  bus.expectWindowAtRefresh = true;
  assert(driver.displayStart(bus, bw.data(), nullptr, RefreshMode::Fast, false));
  assert(bus.oldPlane == lsb);
  assert(bus.lastBwBank == std::vector<uint8_t>(kUc8279X3_BwDu[0]+1, kUc8279X3_BwDu[0]+43));
  driver.displayFinish(bus, bw.data());

  // A failed GC cannot advance OLD. The retry resets the controller and seeds OLD.
  bus.expectWindowAtRefresh = false;
  bus.completeRefresh = false;
  driver.display(bus, msb.data(), nullptr, RefreshMode::StockClean, false);
  assert(bus.oldPlane == bw && !bus.inWindow);
  bus.completeRefresh = bus.expectWindowAtRefresh = true;
  const auto resetsBeforeRetry = bus.resets;
  assert(driver.displayStart(bus, msb.data(), nullptr, RefreshMode::StockClean, false));
  assert(bus.resets == resetsBeforeRetry+1 && bus.oldPlane[0] == uint8_t(~msb[0]));
  driver.displayFinish(bus, msb.data());
  for (bool failBeforeBusy : {false, true}) {
    const auto writes = bus.oldPlaneWrites;
    const auto resets = bus.resets;
    bus.assertBusy = !failBeforeBusy;
    bus.completeRefresh = false;
    assert(driver.displayStart(bus, lsb.data(), nullptr, RefreshMode::Fast, false) == !failBeforeBusy);
    driver.displayFinish(bus, lsb.data());
    assert(bus.oldPlaneWrites == writes && bus.inWindow);
    bus.assertBusy = bus.completeRefresh = true;
    assert(driver.displayStart(bus, msb.data(), nullptr, RefreshMode::Fast, false));
    assert(bus.resets == resets + 1);
    for (size_t i = 0; i < n; ++i) assert(bus.oldPlane[i] == (msb[i] ^ 0xFF));
    driver.displayFinish(bus, msb.data());
    assert(bus.oldPlane == msb && !bus.inWindow);
  }
  driver.cleanupGrayscaleBuffers(bus, bw.data());
  assert(driver.displayStart(bus, msb.data(), nullptr, RefreshMode::StockClean, false));
  assert(bus.oldPlane[0] == uint8_t(~msb[0]));
  driver.displayFinish(bus, msb.data());
  // Idle power-off between pages: POF alone, OLD kept, and the next Fast turn
  // sends PON before DRF and stays a DU differential.
  assert(driver.panelPowered());
  bus.commands.clear();
  driver.powerOffBetweenFrames(bus);
  assert(bus.commands == std::vector<unsigned>{0x02} && !driver.panelPowered());
  driver.powerOffBetweenFrames(bus);
  assert(bus.commands.size() == 1);
  bus.commands.clear();
  const auto keptWrites = bus.oldPlaneWrites;
  assert(driver.displayStart(bus, bw.data(), nullptr, RefreshMode::Fast, false));
  assert(bus.oldPlaneWrites == keptWrites && bus.oldPlane == msb);
  assert(bus.lastBwBank == std::vector<uint8_t>(kUc8279X3_BwDu[0]+1, kUc8279X3_BwDu[0]+43));
  assert(bus.commands.size() >= 2 && bus.commands[bus.commands.size() - 2] == 0x04 && bus.commands.back() == 0x12);
  // A pending refresh keeps the rails on until its finish.
  bus.commands.clear();
  driver.powerOffBetweenFrames(bus);
  assert(bus.commands.empty() && driver.panelPowered());
  driver.displayFinish(bus, bw.data());
  assert(driver.panelPowered());
  for (auto mode : {RefreshMode::StockClean, RefreshMode::Half, RefreshMode::Full}) {
    driver.powerOffBetweenFrames(bus);
    assert(!driver.panelPowered());
    bus.commands.clear();
    bus.expectWindowAtRefresh = mode != RefreshMode::StockClean;
    assert(driver.displayStart(bus, msb.data(), nullptr, mode, false));
    assert(bus.commands[bus.commands.size() - 2] == 0x04 && bus.commands.back() == 0x12);
    driver.displayFinish(bus, msb.data());
    assert(driver.panelPowered());
  }
  bus.expectWindowAtRefresh = true;
  // Stock's regional DU writes NEW, drives the window once, then commits OLD.
  msb[12*99+37] = 0x12;
  msb[12*99+38] = 0x34;
  msb[13*99+37] = 0x56;
  msb[13*99+38] = 0x78;
  bus.commands.clear();
  driver.displayWindow(bus, msb.data(), nullptr, 296, 12, 16, 2, false);
  const std::vector<unsigned> regional = {0x91,0x90,0x13,0x92,0x50,0x20,0x21,0x22,0x23,0x24,
                                         0x91,0x90,0x12,0x100,0x92,0x91,0x90,0x10,0x92};
  assert(bus.commands == regional && !bus.inWindow && bus.cdi == 0xD7);
  assert(bus.window == (std::vector<uint8_t>{1,40,1,55,2,2,2,3,1}));
  assert(bus.newTransfer == (std::vector<uint8_t>{0x56,0x78,0x12,0x34}) && bus.oldTransfer == bus.newTransfer);
  assert(bus.lastBwBank == std::vector<uint8_t>(kUc8279X3_BwDu[0]+1, kUc8279X3_BwDu[0]+43));
  bus.completeRefresh = false;
  driver.displayWindow(bus, bw.data(), nullptr, 296, 12, 16, 2, false);
  assert(bus.oldTransfer != bus.newTransfer);
  bus.completeRefresh = true;
  const auto resets = bus.resets;
  driver.display(bus, bw.data(), nullptr, RefreshMode::Fast, false);
  assert(bus.resets == resets + 1 && bus.oldPlane == bw && bus.newPlane == bw);
  std::cout << "PASS: UC8279 waveforms, window ordering, grayscale, wake and BUSY recovery\n";
}
