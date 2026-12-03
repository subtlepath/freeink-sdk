// The ESP32-S3's octal PSRAM: found over the chip's own command set, then used
// as memory through the MMU.
#undef NDEBUG
#include "../emu/Bus.h"
#include <cassert>
#include <cstring>
#include <iostream>

using namespace freeink::sim::emu;

int main() {
  FlashImage flash;
  const SocDesc& soc = *socForChip(Chip::Esp32S3);
  Bus bus(soc, flash);
  OctalPsram& psram = bus.psram();

  // What ESP-IDF's octal driver does to decide whether a chip is there.
  const uint8_t reference[4] = {0x8D, 0x7C, 0x6B, 0x5A};
  uint8_t read[4] = {};
  psram.command(0x8080, 0, reference, 4, nullptr, 0);
  psram.command(0x0000, 0, nullptr, 0, read, 4);
  assert(std::memcmp(read, reference, 4) == 0);
  uint8_t mode[2] = {};
  psram.command(0x4040, 0, nullptr, 0, mode, 2);
  assert((mode[1] & 0x1F) == 0x0D);  // vendor
  psram.command(0x4040, 2, nullptr, 0, mode, 2);
  assert((mode[0] & 0x07) == 3);  // 64 Mbit
  const uint8_t latency[2] = {0x28, 0x00};
  psram.command(0xC0C0, 0, latency, 2, nullptr, 0);
  psram.command(0x4040, 0, nullptr, 0, mode, 2);
  assert(mode[0] == 0x28 && mode[1] == 0x0D);  // the vendor id is read-only

  // Two neighbouring pages, mapped the wrong way round, as mmu_ll_write_entry
  // leaves them.
  const uint32_t base = 0x3C100000, page = soc.mmu.pageSize;
  bus.setMmuEntry(16, soc.mmu.typeBit | 1);
  bus.setMmuEntry(17, soc.mmu.typeBit | 0);
  assert(bus.read32(base + page) == 0x5A6B7C8D);  // the same bytes the commands wrote
  bus.write32(base, 0x11223344);
  bus.write16(base + 4, 0x5566);
  bus.write8(base + 6, 0x77);
  assert(bus.read32(base) == 0x11223344 && bus.read32(base + 4) == 0x00775566);
  assert(psram.bytes()[page] == 0x44);

  // An access across the two lands in both, and a host pointer never spans them.
  bus.write32(base + page - 2, 0xAABBCCDD);
  assert(bus.read32(base + page - 2) == 0xAABBCCDD);
  assert(psram.bytes()[2 * page - 1] == 0xCC && psram.bytes()[0] == 0xBB);
  assert(bus.hostWrite(base, page) == psram.bytes() + page);
  assert(bus.hostWrite(base + page - 2, 4) == nullptr);
  assert(bus.hostRead(base + page - 2, 4) == nullptr);
  assert(!bus.faulted());

  // The last page works; one past the end of the chip is not memory.
  assert(bus.mapPsram(base, psram.size() - page, page, nullptr));
  assert(!bus.mapPsram(base, psram.size(), page, nullptr));
  bus.setMmuEntry(18, soc.mmu.typeBit | (psram.size() / page));
  bus.read32(base + 2 * page);
  assert(bus.faulted());
  bus.clearFault();

  // A flash page stays read-only.
  assert(bus.mapFlash(base, 0, page, nullptr));
  bus.write32(base, 0);
  assert(bus.faulted());

  // The C3 has no PSRAM, and a probe for one reads an idle bus.
  Bus c3(*socForChip(Chip::Esp32C3), flash);
  c3.psram().command(0x0000, 0, nullptr, 0, read, 4);
  assert(read[0] == 0xFF && !c3.mapPsram(0x3C000000, 0, page, nullptr));
  std::cout << "psram: ok\n";
}
