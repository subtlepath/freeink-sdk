#!/usr/bin/env python3
"""Compile the real UC8253 X3 driver with a recording bus and host Arduino shims."""
from pathlib import Path
import os
import shutil
import subprocess
import tempfile

HERE = Path(__file__).resolve().parent
SOURCE = HERE.parents[1] / "src"
with tempfile.TemporaryDirectory(prefix="uc8253_power-test-") as directory:
    root = Path(directory)
    for folder in ("driver", "bus", "lut"):
        (root / folder).mkdir()
    for name in ("Uc8253X3Driver.cpp", "Uc8253X3Driver.h", "PanelDriver.h", "X3Window.h"):
        shutil.copy2(SOURCE / "driver" / name, root / "driver" / name)
    shutil.copy2(SOURCE / "lut/Uc8253X3Luts.h", root / "lut/Uc8253X3Luts.h")
    shutil.copy2(SOURCE / "lut/UltraChipDirectGrayLuts.h", root / "lut/UltraChipDirectGrayLuts.h")
    shutil.copy2(SOURCE.parent / "include/GrayscaleCapabilities.h", root / "GrayscaleCapabilities.h")
    panel = root / "driver/PanelDriver.h"
    panel.write_text(panel.read_text().replace("../../include/GrayscaleCapabilities.h", "../GrayscaleCapabilities.h"))
    (root / "Arduino.h").write_text('''#pragma once
#include <cstdint>
#include <cstddef>
#include <cstdio>
#define HIGH 1
#define PROGMEM
#define log_e(...) std::fprintf(stderr, __VA_ARGS__)
inline unsigned long millis() { static unsigned long t; return ++t; }
inline void delay(unsigned long) {}
inline int digitalRead(int) { return 0; }
''')
    (root / "BoardConfig.h").write_text('''#pragma once
namespace BoardConfig {
inline struct { unsigned short displayWidth=792, displayHeight=528; unsigned displaySpiHz=0; } ACTIVE;
}
''')
    (root / "bus/EpdBus.h").write_text('''#pragma once
#include <cstdint>
#include <cstddef>
#include <vector>
#include <cstring>
namespace freeink {
enum class BusyPolarity { X3TwoPhase };
class EpdBus {
  uint8_t command=0;
public:
  std::vector<uint8_t> oldPlane, newPlane, lastBank, rawRegisters;
  std::vector<uint8_t> oldAtRefresh, fullTransfer, oldTransfer, window, cdiBytes, cdiAtRefresh, lut[5];
  std::vector<unsigned> commands;
  unsigned powerOns=0, refreshes=0, pollingRefreshWaits=0, interruptWaits=0;
  unsigned resets=0, oldPlaneWrites=0, targetPaints=0;
  bool failRefresh=false;
  uint8_t cdi=0;
  void cmd(uint8_t c) {
    command=c; commands.push_back(c);
    if(c == 4) ++powerOns;
    if(c == 0x13) fullTransfer.clear();
    if(c == 0x10) oldTransfer.clear();
    if(c == 0x12) { ++refreshes; oldAtRefresh = oldPlane; cdiAtRefresh = cdiBytes; }
  }
  void cmdData2(uint8_t c, uint8_t a, uint8_t b) {
    cmd(c); if(c == 0x50) { cdi=a; cdiBytes={a,b}; } data(a); data(b);
  }
  void data(uint8_t) {}
  void data(const uint8_t* p, size_t n) {
    if(command == 0x90) window.assign(p,p+n);
    if(n == 42 || n == 49) {
      if(command >= 0x20 && command <= 0x24) lut[command-0x20].assign(p,p+n);
      if(command == 0x20) rawRegisters.clear();
      rawRegisters.push_back(command);
      if(command == 0x20) lastBank.assign(p,p+n);
    }
  }
  void cmdData(uint8_t c, const uint8_t* p, size_t n) { cmd(c); data(p,n); }
  void sendPlaneFlipped(uint8_t c, const uint8_t* p, uint16_t h, uint16_t wb) {
    cmd(c);
    if(c == 0x10) ++oldPlaneWrites;
    (c == 0x10 ? oldPlane : newPlane).assign(p,p+size_t(h)*wb);
  }
  void fillPlane(uint8_t c, uint8_t v, uint16_t h, uint16_t wb) {
    cmd(c);
    (c == 0x10 ? oldPlane : newPlane).assign(size_t(h)*wb,v);
  }
  void reset(int) { ++resets; }
  bool waitBusy(const char* tag, bool = true) {
    if (!std::strcmp(tag, " X3_BW_TARGET_DRF")) ++targetPaints;
    if (!std::strcmp(tag, " X3_DRF")) {
      commands.push_back(0x100);
      ++pollingRefreshWaits;
      if (failRefresh) {
        failRefresh = false;
        return false;
      }
    }
    return true;
  }
  void waitRefreshComplete(const char*) { ++interruptWaits; }
  struct Pins { int8_t busy=0; };
  Pins pins() const { return {}; }
  struct Transaction {
    EpdBus& bus;
    void writeBytes(const uint8_t* p, size_t n) {
      if (bus.command == 0x13) bus.fullTransfer.insert(bus.fullTransfer.end(),p,p+n);
      if (bus.command == 0x10) bus.oldTransfer.insert(bus.oldTransfer.end(),p,p+n);
    }
    void end() {}
  };
  Transaction beginTxn() { return {*this}; }
};
}
''')
    (root / "test.cpp").write_text("""
#include <cassert>
#include <algorithm>
#include <vector>
#include <iostream>
#include "driver/Uc8253X3Driver.h"
int main() {
 freeink::EpdBus bus; freeink::Uc8253X3Driver d;
 const auto caps = d.grayscaleCapabilities();
 assert(caps.supported() && caps.stripUploads && !caps.asyncBase && !caps.stagingWhileBusy);
 assert(d.grayscaleCapabilities(freeink::GrayscaleMode::Direct).base == freeink::GrayscaleBase::Combined);
 std::vector<uint8_t> fb(792/8*528, 0xAA); d.begin(bus);
 // Rollback: both splash and first real screen clean; only the third paint is fast.
 assert(!d.supportsAsyncDisplay());
 assert(!d.displayStart(bus,fb.data(),nullptr,freeink::RefreshMode::Fast,false));
 assert(bus.refreshes == 2 && bus.pollingRefreshWaits == 2);
 assert(bus.oldPlane == fb && bus.newPlane == fb);
 d.displayFinish(bus,fb.data());
 assert(bus.refreshes == 2);
 d.display(bus,fb.data(),nullptr,freeink::RefreshMode::Fast,false);
 assert(bus.refreshes == 5 && bus.pollingRefreshWaits == 5);
 d.display(bus,fb.data(),nullptr,freeink::RefreshMode::Fast,false);
 assert(bus.refreshes == 6 && bus.pollingRefreshWaits == 6 && bus.interruptWaits == 0);
 const auto& config = freeink::uc8253X3DefaultConfig();
 assert(bus.cdi == 0xA9);
 assert(bus.lastBank == std::vector<uint8_t>(config.normal.vcom, config.normal.vcom + 42));
 assert(bus.powerOns == 1);
 // Regional DU sends only these two bytes per row, in gate order, to each plane.
 fb[12*99+37] = 0x12;
 fb[12*99+38] = 0x34;
 fb[13*99+37] = 0x56;
 fb[13*99+38] = 0x78;
 bus.commands.clear();
 d.displayWindow(bus, fb.data(), nullptr, 296, 12, 16, 2, false);
 const std::vector<unsigned> regional = {0x91,0x90,0x13,0x92,0x50,0x20,0x21,0x22,0x23,0x24,
                                        0x91,0x90,0x12,0x100,0x92,0x50,0x91,0x90,0x10,0x92};
 assert(bus.commands == regional);
 assert(bus.window == (std::vector<uint8_t>{1,40,1,55,2,2,2,3,1}));
 assert(bus.fullTransfer == (std::vector<uint8_t>{0x56,0x78,0x12,0x34}) && bus.oldTransfer == bus.fullTransfer);
 assert(bus.lastBank == std::vector<uint8_t>(config.normal.vcom, config.normal.vcom + 42));
 fb[12*99+37] = fb[12*99+38] = fb[13*99+37] = fb[13*99+38] = 0xAA;
 // A scheduled clean keeps the previous page until BUSY signals completion.
 const auto oldPage = fb;
 for (size_t i=0; i<fb.size(); ++i) fb[i] = uint8_t(i / 99 + 3 * i);
 bus.commands.clear();
 d.display(bus,fb.data(),nullptr,freeink::RefreshMode::StockClean,false);
 const std::vector<unsigned> stock = {0x13,0x50,0x20,0x21,0x22,0x23,0x24,0x12,0x100,
                                      0x50,0x91,0x90,0x10,0x92};
 assert(bus.commands == stock && bus.oldAtRefresh == oldPage && bus.oldPlane == fb);
 assert(bus.window == (std::vector<uint8_t>{0,0,3,0x17,0,0,2,0x0F,1}));
 assert(bus.cdiBytes == (std::vector<uint8_t>{0xA9,7}) && bus.cdiAtRefresh == bus.cdiBytes);
 const uint8_t* rows[] = {config.full.vcom,config.full.ww,config.full.bw,config.full.wb,config.full.bb};
 for (int i=0; i<5; ++i) assert(bus.lut[i] == std::vector<uint8_t>(rows[i], rows[i]+42));
 assert(bus.fullTransfer.size() == 600 * 99);
 for (int y=0; y<528; ++y) {
   assert(std::equal(fb.begin()+99*y,fb.begin()+99*(y+1),bus.fullTransfer.begin()+99*(527-y)));
 }
 assert(std::all_of(bus.fullTransfer.begin()+fb.size(),bus.fullTransfer.end(),[](uint8_t b){return b==0xFF;}));
 // The next ordinary turn diffs from the page committed by GC.
 fb.front() ^= 0xff;
 const auto afterClean = bus.oldPlane;
 d.display(bus,fb.data(),nullptr,freeink::RefreshMode::Fast,false);
 assert(bus.oldAtRefresh == afterClean && bus.oldPlane == fb);
 assert(bus.lastBank == std::vector<uint8_t>(config.normal.vcom, config.normal.vcom + 42));
 d.display(bus,fb.data(),nullptr,freeink::RefreshMode::Full,false);
 assert(bus.cdi == 0x29);
 assert(bus.lastBank == std::vector<uint8_t>(config.fast.vcom, config.fast.vcom + 42));
 assert(bus.powerOns == 1);
 d.display(bus,fb.data(),nullptr,freeink::RefreshMode::Fast,false);
 assert(bus.cdi == 0xA9);
 assert(bus.lastBank == std::vector<uint8_t>(config.normal.vcom, config.normal.vcom + 42));
 d.display(bus,fb.data(),nullptr,freeink::RefreshMode::Half,true);
 d.display(bus,fb.data(),nullptr,freeink::RefreshMode::Fast,false);
 assert(bus.powerOns == 2);
 for (auto fallback : {freeink::RefreshMode::Half, freeink::RefreshMode::Fast}) {
   const auto before = bus.refreshes;
   d.beginGrayscale(bus, fb.data(), freeink::GrayscaleMode::Direct, fallback, false);
   d.copyGrayscaleLsb(bus, fb.data());
   d.copyGrayscaleMsb(bus, fb.data());
   assert(bus.refreshes == before);
   d.displayGray(bus, fb.data(), false, nullptr, true);
   assert(bus.refreshes == before + 1);
   const auto vcom = freeink::uc8253X3DefaultConfig().directGray->vcom;
   assert(bus.lastBank == std::vector<uint8_t>(vcom, vcom + 42));
   d.cleanupGrayscaleBuffers(bus, fb.data());
   d.display(bus,fb.data(),nullptr,freeink::RefreshMode::Full,false);
   assert(bus.newPlane == fb && bus.oldPlane == fb);
 }
 // Rollback: restored B/W RAM permits a differential gray base after an AA pass.
 d.display(bus,fb.data(),nullptr,freeink::RefreshMode::Fast,false);
 d.copyGrayscaleLsb(bus, fb.data());
 d.copyGrayscaleMsb(bus, fb.data());
 d.displayGray(bus, fb.data(), false, nullptr, false);
 d.cleanupGrayscaleBuffers(bus, fb.data());
 const auto before = bus.refreshes;
 d.beginGrayscale(bus, fb.data(), freeink::GrayscaleMode::Absolute, freeink::RefreshMode::Half, false);
 assert(bus.refreshes == before + 1 && bus.interruptWaits == 0);
 d.display(bus,fb.data(),nullptr,freeink::RefreshMode::Half,false);
 const auto oldWrites = bus.oldPlaneWrites;
 const auto resets = bus.resets;
 const auto targetPaints = bus.targetPaints;
 fb.front() ^= 0xFF;
 bus.failRefresh = true;
 d.display(bus,fb.data(),nullptr,freeink::RefreshMode::StockClean,false);
 assert(bus.oldPlaneWrites == oldWrites && bus.oldPlane != fb);
 d.display(bus,fb.data(),nullptr,freeink::RefreshMode::StockClean,false);
 assert(bus.resets == resets + 1 && bus.targetPaints == targetPaints + 1);
 assert(bus.oldPlane == fb && bus.newPlane == fb);
 d.begin(bus);
 d.skipInitialResync();
 bus.commands.clear();
 d.display(bus,fb.data(),nullptr,freeink::RefreshMode::StockClean,false);
 assert(bus.commands != stock && bus.lastBank == std::vector<uint8_t>(config.half.vcom, config.half.vcom+42));
 d.cleanupGrayscaleBuffers(bus,oldPage.data());
 bus.commands.clear();
 d.display(bus,fb.data(),nullptr,freeink::RefreshMode::StockClean,false);
 assert(bus.commands != stock && bus.lastBank == std::vector<uint8_t>(config.half.vcom, config.half.vcom+42));
 {
   // Idle power-off between pages: POF alone, DTM1/DTM2 kept, and the next
   // refresh of every kind sends PON first. The next Fast stays a differential
   // page turn instead of taking the wake-transition Half.
   freeink::EpdBus b2; freeink::Uc8253X3Driver x;
   std::vector<uint8_t> shown(792/8*528, 0x5A), next(792/8*528, 0xC3);
   x.begin(b2);
   x.display(b2,shown.data(),nullptr,freeink::RefreshMode::Fast,false);
   x.display(b2,shown.data(),nullptr,freeink::RefreshMode::Fast,false);
   assert(x.panelPowered());
   b2.commands.clear();
   x.powerOffBetweenFrames(b2);
   assert(b2.commands == std::vector<unsigned>{0x02} && !x.panelPowered());
   x.powerOffBetweenFrames(b2);
   assert(b2.commands.size() == 1);
   const auto ponFirst = [&b2] {
     const auto pon = std::find(b2.commands.begin(), b2.commands.end(), 4u);
     const auto drf = std::find(b2.commands.begin(), b2.commands.end(), 0x12u);
     return pon != b2.commands.end() && pon < drf && std::count(b2.commands.begin(), b2.commands.end(), 4u) == 1;
   };
   b2.commands.clear();
   auto refreshes = b2.refreshes;
   x.display(b2,next.data(),nullptr,freeink::RefreshMode::Fast,false);
   assert(ponFirst() && b2.refreshes == refreshes + 1 && x.panelPowered());
   assert(b2.oldAtRefresh == shown && b2.oldPlane == next);
   assert(b2.lastBank == std::vector<uint8_t>(config.normal.vcom, config.normal.vcom + 42));
   for (auto mode : {freeink::RefreshMode::StockClean, freeink::RefreshMode::Half, freeink::RefreshMode::Full}) {
     x.powerOffBetweenFrames(b2);
     assert(!x.panelPowered());
     b2.commands.clear();
     x.display(b2,next.data(),nullptr,mode,false);
     assert(ponFirst() && x.panelPowered());
     if (mode == freeink::RefreshMode::StockClean) assert(b2.oldAtRefresh == next);
     if (mode == freeink::RefreshMode::Half)
       assert(b2.lastBank == std::vector<uint8_t>(config.half.vcom, config.half.vcom + 42));
   }
   // A turnOff refresh still powers down as before, and the next turn after it
   // keeps the wake-transition Half.
   x.powerOffBetweenFrames(b2);
   b2.commands.clear();
   x.display(b2,shown.data(),nullptr,freeink::RefreshMode::Fast,true);
   assert(ponFirst() && std::count(b2.commands.begin(), b2.commands.end(), 2u) == 1 && !x.panelPowered());
   x.display(b2,next.data(),nullptr,freeink::RefreshMode::Fast,false);
   assert(b2.lastBank == std::vector<uint8_t>(config.half.vcom, config.half.vcom + 42));
 }
 std::cout << "PASS: UC8253 waveform selection, refresh recovery, power and grayscale\\n";
}
""")
    exe = root / "test_uc8253_power"
    subprocess.run([os.environ.get("CXX", "c++"), "-std=c++17", "-Wall", "-Wextra",
                    "-Wno-unused-parameter", "-I"+str(root), str(root / "test.cpp"),
                    str(root / "driver/Uc8253X3Driver.cpp"), "-o", str(exe)], check=True)
    subprocess.run([str(exe)], check=True)
