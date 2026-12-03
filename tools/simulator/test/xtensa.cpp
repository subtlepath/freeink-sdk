// Instructions whose emulation has been wrong before, run one at a time.
#undef NDEBUG
#include "../emu/XtensaCore.h"
#include <cassert>
#include <cstring>
#include <iostream>

using namespace freeink::sim::emu;

int main() {
  FlashImage flash;
  const SocDesc& soc = *socForChip(Chip::Esp32S3);
  Bus bus(soc, flash);
  const uint32_t code = 0x3FC90000, data = 0x3FC91000;
  bus.addRam(code, 0x2000, "test");
  XtensaCore cpu(bus, soc, nullptr);
  auto run = [&](uint32_t instruction) {
    bus.write32(code, instruction);
    cpu.setPc(code);
    cpu.run(1);
  };
  // arg(n) and setArg(n) are a(n + 2).
  cpu.reset(code);
  cpu.setSpecialRegister(224, 1);  // CPENABLE: the FPU

  cpu.setArg(2, 0xFFFFFFFB);
  run(0x233400);  // sext a3, a4, 7: the bits above the field do not count
  assert(cpu.arg(1) == 0xFFFFFFFB);
  cpu.setArg(2, 0x12345680);
  run(0x233400);
  assert(cpu.arg(1) == 0xFFFFFF80);

  bus.write32(data, 0x3F800000);
  bus.write32(data + 8, 0x40000000);
  cpu.setArg(3, data);
  run(0x028533);  // lsip f3, a5, 8: load first, then move the base on
  assert(cpu.arg(3) == data + 8);
  run(0xFA6340);  // rfr a6, f3
  assert(cpu.arg(4) == 0x3F800000);

  run(0xFA1330);  // const.s f1, 3
  run(0xFA7140);  // rfr a7, f1
  assert(cpu.arg(5) == 0x3F000000);

  // An exception vector uses CALL0 before it saves PS, so CALLINC must survive.
  const uint32_t callInc = cpu.specialRegister(230) & 0x30000;
  assert(callInc == 0x20000);
  run(0x000005);  // call0
  assert((cpu.specialRegister(230) & 0x30000) == callInc);
  std::cout << "xtensa: ok\n";
}
