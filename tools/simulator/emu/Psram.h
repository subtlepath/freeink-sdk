#pragma once

// FreeInk emulator — the octal PSRAM an ESP32-S3 board carries.
//
// The chip is reached two ways, and both see the same bytes. At boot the
// firmware talks to it directly, as a command-driven part on the flash bus's
// second chip select: it sets the latency, writes a word and reads it back to
// find out whether anything is there, then reads the mode registers to learn
// how big it is. After that the MMU maps it into the cached data window and it
// is ordinary memory, which is Bus's side of the job.
//
// Bus width, DTR timing and latency are not modelled, so the firmware's timing
// calibration finds every setting it tries working.

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <vector>

namespace freeink::sim::emu {

class OctalPsram {
 public:
  explicit OctalPsram(uint32_t size) : data_(size, 0) {
    // What an AP Memory APS6408L answers, with the density taken from the size.
    uint8_t density = 0;
    switch (size / (1024 * 1024)) {
      case 4: density = 1; break;
      case 8: density = 3; break;
      case 16: density = 5; break;
      case 32: density = 7; break;
      default: break;
    }
    mode_[1] = 0x0D;                                           // vendor: AP Memory
    mode_[2] = static_cast<uint8_t>(0x80 | (2 << 3) | density);  // good die, generation 3
    mode_[3] = 0x60;                                           // 3 V, fast refresh
  }

  bool fitted() const { return !data_.empty(); }
  uint32_t size() const { return static_cast<uint32_t>(data_.size()); }
  uint8_t* bytes() { return data_.data(); }

  // One transaction on the chip's own command set. `rx` must hold `rxLength`
  // bytes; anything the chip does not drive reads as an idle bus.
  void command(uint32_t opcode, uint32_t address, const uint8_t* tx, size_t txLength, uint8_t* rx,
               size_t rxLength) {
    if (rxLength) std::memset(rx, 0xFF, rxLength);
    if (!fitted()) return;
    switch (opcode & 0xFFFF) {
      case 0x0000:  // synchronous read
        if (address < size()) {
          std::memcpy(rx, data_.data() + address, std::min<size_t>(rxLength, size() - address));
        }
        return;
      case 0x8080:  // synchronous write
        if (address < size()) {
          std::memcpy(data_.data() + address, tx, std::min<size_t>(txLength, size() - address));
        }
        return;
      case 0x4040:  // mode register read; a longer read carries on to the next
        for (size_t i = 0; i < rxLength && address + i < sizeof(mode_); ++i) rx[i] = mode_[address + i];
        return;
      case 0xC0C0:  // mode register write
        // A write always clocks two bytes, and only the first is for the
        // register addressed. MR1-MR3 identify the part and are read-only.
        if (txLength && (address == 0 || address == 4 || address == 8)) mode_[address] = tx[0];
        return;
      default:
        return;
    }
  }

 private:
  std::vector<uint8_t> data_;
  uint8_t mode_[9] = {};
};

}  // namespace freeink::sim::emu
