// The flash controller, driven the way ESP-IDF's two drivers drive it: user
// transactions (memspi_host_driver.c) and dedicated commands
// (spi_flash_hal_iram.c).
#undef NDEBUG
#include "../emu/FlashController.h"
#include <cassert>
#include <cstring>
#include <iostream>

using namespace freeink::sim::emu;

namespace {
constexpr uint32_t kAddress = 0x123000;
FlashImage flash;
FlashControllerDevice spi("SPI1", 0x60002000, flash);

void set(uint32_t offset, uint32_t value) { spi.write(offset, value, 0xFFFFFFFFu); }

// spi_flash_hal_common_command. Addresses are right-aligned in the register.
uint32_t user(uint8_t opcode, int addressBits, uint32_t address, int mosiBytes, uint32_t mosi, int misoBytes) {
  set(0x18, (1u << 31) | (addressBits ? 1u << 30 : 0) | (misoBytes ? 1u << 28 : 0) | (mosiBytes ? 1u << 27 : 0));
  set(0x1C, addressBits ? static_cast<uint32_t>(addressBits - 1) << 26 : 0);
  set(0x20, (7u << 28) | opcode);
  set(0x04, address);
  set(0x24, mosiBytes ? mosiBytes * 8 - 1 : 0);
  set(0x28, misoBytes ? misoBytes * 8 - 1 : 0);
  if (mosiBytes) set(0x58, mosi);
  set(0x00, 1u << 18);
  return spi.read(0x58);
}

bool userWriteEnabled() { return (user(0x05, 0, 0, 0, 0, 1) & 2) != 0; }
bool dedicatedWriteEnabled() {
  set(0x00, 1u << 27);
  return (spi.read(0x2C) & 2) != 0;
}
uint32_t stored(uint32_t address) {
  uint32_t value;
  flash.read(address, reinterpret_cast<uint8_t*>(&value), 4);
  return value;
}
}  // namespace

int main() {
  flash.blank(4 * 1024 * 1024);

  // User transactions.
  user(0x06, 0, 0, 0, 0, 0);
  assert(userWriteEnabled());
  user(0x02, 24, kAddress, 4, 0x11223344, 0);
  assert(stored(kAddress) == 0x11223344);
  assert(!userWriteEnabled());  // a chip that took the command drops the bit
  assert(user(0x03, 24, kAddress, 0, 0, 4) == 0x11223344);
  // The S3 sends an erase's low address byte as data; the C3 does not.
  user(0x06, 0, 0, 0, 0, 0);
  user(0x20, 16, kAddress >> 8, 1, kAddress & 0xFF, 0);
  assert(stored(kAddress) == 0xFFFFFFFF && !userWriteEnabled());
  user(0x02, 24, kAddress, 4, 0x11223344, 0);
  user(0x20, 24, kAddress, 0, 0, 0);
  assert(stored(kAddress) == 0xFFFFFFFF);

  // Dedicated commands. The address register's top byte is the write's length.
  set(0x00, 1u << 30);
  assert(dedicatedWriteEnabled());
  for (uint32_t word = 0; word < 16; ++word) set(0x58 + word * 4, 0);
  set(0x04, kAddress | (4u << 24));
  set(0x00, 1u << 25);
  assert(stored(kAddress) == 0 && stored(kAddress + 4) == 0xFFFFFFFF);
  assert(!dedicatedWriteEnabled());
  set(0x00, 1u << 30);
  set(0x04, kAddress);
  set(0x00, 1u << 24);
  assert(stored(kAddress) == 0xFFFFFFFF && !dedicatedWriteEnabled());
  set(0x00, 1u << 30);
  set(0x00, 1u << 29);
  assert(!dedicatedWriteEnabled());
  std::cout << "flash: ok\n";
}
