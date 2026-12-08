#pragma once

#include "../bus/EpdBus.h"

namespace freeink {

// Framebuffer coordinates are top-down. Both X3 controllers address the
// corresponding gate rows in reverse order.
struct X3Window {
  uint16_t x, y, w, h;

  bool fits(uint16_t panelW, uint16_t panelH) const {
    return w && h && x % 8 == 0 && w % 8 == 0 && x + w <= panelW && y + h <= panelH;
  }

  void enter(EpdBus& bus, uint16_t panelH) const {
    const uint16_t xEnd = x + w - 1;
    const uint16_t gateStart = panelH - y - h;
    const uint16_t gateEnd = panelH - y - 1;
    const uint8_t ptl[] = {
        uint8_t(x >> 8), uint8_t(x), uint8_t(xEnd >> 8), uint8_t(xEnd),
        uint8_t(gateStart >> 8), uint8_t(gateStart), uint8_t(gateEnd >> 8), uint8_t(gateEnd), 0x01};
    bus.cmd(0x91);  // PTIN
    bus.cmdData(0x90, ptl, sizeof(ptl));
  }

  void write(EpdBus& bus, uint8_t plane, const uint8_t* fb, uint16_t stride) const {
    bus.cmd(plane);
    auto txn = bus.beginTxn();
    for (int row = y + h - 1; row >= y; --row) {
      txn.writeBytes(fb + uint32_t(row) * stride + x / 8, w / 8);
    }
  }
};

}  // namespace freeink
