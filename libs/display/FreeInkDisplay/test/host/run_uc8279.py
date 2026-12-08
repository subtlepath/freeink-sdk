#!/usr/bin/env python3
"""Compile the real UC8279 driver with a recording bus and host Arduino shims."""
from pathlib import Path
import os
import shutil
import subprocess
import tempfile

HERE = Path(__file__).resolve().parent
SOURCE = HERE.parents[1] / "src"
with tempfile.TemporaryDirectory(prefix="uc8279-test-") as directory:
    root = Path(directory)
    for folder in ("driver", "bus", "lut"):
        (root / folder).mkdir()
    for name in ("Uc8279Driver.cpp", "Uc8279Driver.h", "PanelDriver.h", "X3Window.h"):
        shutil.copy2(SOURCE / "driver" / name, root / "driver" / name)
    shutil.copy2(SOURCE / "lut/Uc8279X3Luts.h", root / "lut/Uc8279X3Luts.h")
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
struct FakeSerial {
  explicit operator bool() const { return false; }
  template<class... Args> void printf(const char*, Args...) {}
};
inline FakeSerial Serial;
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
#include <cassert>
#include <string>
namespace freeink {
enum class BusyPolarity { X3TwoPhase };
class EpdBus {
  uint8_t command=0;
public:
  std::vector<uint8_t> oldPlane, newPlane, lastBank, rawRegisters, lastBwBank;
  std::vector<uint8_t> bwLut[5];
  std::vector<uint8_t> window, oldTransfer, newTransfer;
  uint8_t cdi=0;
  std::vector<unsigned> commands;
  unsigned refreshes=0, resets=0, oldPlaneWrites=0;
  bool inWindow=false, assertBusy=true, completeRefresh=true, expectWindowAtRefresh=true;
  void cmd(uint8_t c) {
    command=c;
    commands.push_back(c);
    if(c==0x91) inWindow=true;
    if(c==0x92) inWindow=false;
    if(c==0x10) oldTransfer.clear();
    if(c==0x13) newTransfer.clear();
    if(c==0x12) { assert(inWindow == expectWindowAtRefresh); ++refreshes; }
  }
  void data(uint8_t b) { if(command == 0x50) cdi=b; }
  void data(const uint8_t* p, size_t n) {
    if(command == 0x90) window.assign(p, p + n);
    if(command >= 0x20 && command <= 0x24 && n == 42) bwLut[command-0x20].assign(p,p+n);
    if(command == 0x20 && n == 42) lastBwBank.assign(p,p+n);
    if(n == 49) {
      if(command == 0x20) rawRegisters.clear();
      rawRegisters.push_back(command);
      if(command == 0x20) lastBank.assign(p,p+n);
    }
  }
  void cmdData(uint8_t c, const uint8_t* p, size_t n) { cmd(c); data(p,n); }
  void sendPlaneFlippedInverted(uint8_t c, const uint8_t* p, uint16_t h, uint16_t wb) {
    sendPlaneFlipped(c, p, h, wb);
    auto& dst = c == 0x10 ? oldPlane : newPlane;
    for(auto& b : dst) b = ~b;
  }
  void sendPlaneFlipped(uint8_t c, const uint8_t* p, uint16_t h, uint16_t wb) {
    assert(inWindow);
    cmd(c);
    if(c==0x10) ++oldPlaneWrites;
    (c == 0x10 ? oldPlane : newPlane).assign(p,p+size_t(h)*wb);
  }
  void fillPlane(uint8_t c, uint8_t v, uint16_t h, uint16_t wb) {
    assert(inWindow);
    cmd(c);
    if(c==0x10) ++oldPlaneWrites;
    (c == 0x10 ? oldPlane : newPlane).assign(size_t(h)*wb,v);
  }
  void reset(int) { ++resets; inWindow=false; }
  bool waitBusy(const char* tag, bool = true) {
    if (tag == std::string(" 8279_window_DRF")) {
      commands.push_back(0x100);
      return completeRefresh;
    }
    return true;
  }
  bool isBusy() const { return assertBusy; }
  bool waitRefreshComplete(const char*, bool busyAsserted) {
    assert(busyAsserted && inWindow == expectWindowAtRefresh);
    commands.push_back(0x100);
    return completeRefresh;
  }
  struct Transaction {
    EpdBus& bus;
    void writeBytes(const uint8_t* data, size_t len) {
      assert(bus.inWindow);
      auto& dest = bus.command == 0x10 ? bus.oldTransfer : bus.newTransfer;
      dest.insert(dest.end(), data, data + len);
    }
    void end() {}
  };
  Transaction beginTxn() { return {*this}; }
};
}
''')
    exe = root / "test_uc8279"
    subprocess.run([os.environ.get("CXX", "c++"), "-std=c++17", "-Wall", "-Wextra",
                    "-Wno-unused-parameter", "-I"+str(root), str(HERE / "test_uc8279.cpp"),
                    str(root / "driver/Uc8279Driver.cpp"), "-o", str(exe)], check=True)
    subprocess.run([str(exe)], check=True)
