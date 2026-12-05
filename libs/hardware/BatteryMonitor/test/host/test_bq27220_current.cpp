// BatteryMonitor::readCurrentMa() and readAverageCurrentMa() against a model BQ27220,
// and the boards whose gauge has no current register. Built twice: with the I2C
// gauge backend, and without it (every board then has no current to read).
#include <Wire.h>

#include <cstdio>
#include <map>

#include "../../src/BatteryMonitor.cpp"

namespace {

int checksRun = 0;
int checksFailed = 0;

#define CHECK(condition)                                               \
  do {                                                                 \
    ++checksRun;                                                       \
    if (!(condition)) {                                                \
      ++checksFailed;                                                  \
      std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #condition); \
    }                                                                  \
  } while (0)

// The gauge's 16-bit little-endian registers, the reads they took, and a bus that
// can refuse them.
struct FakeGauge {
  std::map<uint8_t, uint16_t> regs;
  std::map<uint8_t, int> reads;
  int transactions = 0;  // to any address
  bool refuse = false;
};
FakeGauge gauge;

void reset(const BoardConfig::BoardProfile& board) {
  gauge = FakeGauge();
  BoardConfig::ACTIVE = board;
}

constexpr int16_t UNTOUCHED = 12345;

#if FREEINK_BATTERY_I2C_GAUGE
// Current() and AverageCurrent() are separate registers, read as signed mA with the
// gauge's own sign: positive into the battery.
void testX3ReadsBothRegistersSigned() {
  reset(BoardConfig::XTEINK_X3);
  const BatteryMonitor battery;
  gauge.regs[0x0C] = 0xFFD3;  // -45 mA, a page on battery
  gauge.regs[0x14] = 0xFFE7;  // -25 mA
  int16_t ma = UNTOUCHED;
  CHECK(battery.readCurrentMa(ma));
  CHECK(ma == -45);
  CHECK(battery.readAverageCurrentMa(ma));
  CHECK(ma == -25);
  CHECK(gauge.reads[0x0C] == 1);
  CHECK(gauge.reads[0x14] == 1);
  CHECK(gauge.transactions == 2);  // one short read each

  gauge.regs[0x0C] = 312;  // charging
  gauge.regs[0x14] = 280;
  CHECK(battery.readCurrentMa(ma));
  CHECK(ma == 312);
  CHECK(battery.readAverageCurrentMa(ma));
  CHECK(ma == 280);

  gauge.regs[0x0C] = 0;  // full, on the cable
  CHECK(battery.readCurrentMa(ma));
  CHECK(ma == 0);
  gauge.regs[0x0C] = 0x8000;
  CHECK(battery.readCurrentMa(ma));
  CHECK(ma == INT16_MIN);

  // The X3's other panel shares the gauge.
  reset(BoardConfig::XTEINK_X3_UC8279);
  gauge.regs[0x0C] = 0xFB50;  // -1200 mA
  CHECK(battery.readCurrentMa(ma));
  CHECK(ma == -1200);
}

// The sign agrees with isCharging(), which uses Current() on a gauge with no charger IC.
void testSignMatchesCharging() {
  reset(BoardConfig::XTEINK_X3);
  const BatteryMonitor battery;
  for (const uint16_t raw : {uint16_t{0xFFD3}, uint16_t{0}, uint16_t{150}}) {
    gauge.regs[0x0C] = raw;
    int16_t ma = UNTOUCHED;
    CHECK(battery.readCurrentMa(ma));
    CHECK(battery.isCharging() == (ma > 0));
  }
}

void testFailedReadLeavesValue() {
  reset(BoardConfig::XTEINK_X3);
  const BatteryMonitor battery;
  gauge.regs[0x0C] = 312;
  gauge.refuse = true;
  int16_t ma = UNTOUCHED;
  CHECK(!battery.readCurrentMa(ma));
  CHECK(ma == UNTOUCHED);
  CHECK(!battery.readAverageCurrentMa(ma));
  CHECK(ma == UNTOUCHED);
}

// isCharging(&known): a gauge that answers is known, one that does not is "no opinion"
// (false, known false), never "not charging". STAT-pin boards are always known; a board
// with neither a gauge's current nor a pin nor a charger (X4) never is.
void testChargingKnown() {
  reset(BoardConfig::XTEINK_X3);
  const BatteryMonitor x3;
  bool known = false;
  gauge.regs[0x0C] = 150;
  CHECK(x3.isCharging(&known) && known);
  gauge.regs[0x0C] = 0xFFD3;
  CHECK(!x3.isCharging(&known) && known);
  gauge.regs[0x0C] = 150;
  gauge.refuse = true;
  known = true;
  CHECK(!x3.isCharging(&known) && !known);
  CHECK(!x3.isCharging());  // (the old form: false, as before)

  for (const auto& board : {BoardConfig::XTEINK_X4_PRO, BoardConfig::XTEINK_X4_CLASSIC}) {
    reset(board);
    const BatteryMonitor s3;  // (CW2017: STAT GPIO21, active-high)
    gauge.refuse = true;
    hostDigitalPin = HIGH;
    known = false;
    CHECK(s3.isCharging(&known) && known);
    hostDigitalPin = LOW;
    known = false;
    CHECK(!s3.isCharging(&known) && known);
  }

  reset(BoardConfig::XTEINK_X4);
  const BatteryMonitor x4;
  known = true;
  CHECK(!x4.isCharging(&known) && !known);
}

// CW2017 (X4 Pro, X4 Classic), CW2015, the AXP2101, ADC boards (X4), the PMIC and a
// charger with no gauge (Picco) have no current register: false, untouched, no I2C.
void testBoardsWithoutCurrentAreLeftAlone() {
  for (const auto& board : {BoardConfig::XTEINK_X4, BoardConfig::XTEINK_X4_PRO, BoardConfig::XTEINK_X4_CLASSIC,
                            BoardConfig::EEGO_A4, BoardConfig::WS_EPAPER_397, BoardConfig::PAPER_MONO,
                            BoardConfig::PICCO}) {
    reset(board);
    const BatteryMonitor battery;
    gauge.regs[0x0C] = 312;
    gauge.regs[0x14] = 280;
    int16_t ma = UNTOUCHED;
    CHECK(!battery.readCurrentMa(ma));
    CHECK(!battery.readAverageCurrentMa(ma));
    CHECK(ma == UNTOUCHED);
    CHECK(gauge.transactions == 0);
  }
}

#else
// Without the I2C gauge backend nothing is read, even on an X3.
void testNoGaugeBackend() {
  reset(BoardConfig::XTEINK_X3);
  const BatteryMonitor battery;
  gauge.regs[0x0C] = 312;
  int16_t ma = UNTOUCHED;
  CHECK(!battery.readCurrentMa(ma));
  CHECK(!battery.readAverageCurrentMa(ma));
  CHECK(ma == UNTOUCHED);
  CHECK(gauge.transactions == 0);
}
#endif

}  // namespace

bool hostI2cWrite(const uint8_t, const std::vector<uint8_t>&) {
  ++gauge.transactions;
  return !gauge.refuse;
}

bool hostI2cRead(const uint8_t addr, const uint8_t reg, uint8_t* out, const size_t length) {
  ++gauge.transactions;
  if (gauge.refuse || addr != 0x55 || length != 2 || gauge.regs.count(reg) == 0) return false;
  ++gauge.reads[reg];
  out[0] = gauge.regs[reg] & 0xFF;
  out[1] = gauge.regs[reg] >> 8;
  return true;
}

int main() {
#if FREEINK_BATTERY_I2C_GAUGE
  testX3ReadsBothRegistersSigned();
  testSignMatchesCharging();
  testFailedReadLeavesValue();
  testChargingKnown();
  testBoardsWithoutCurrentAreLeftAlone();
#else
  testNoGaugeBackend();
#endif

  std::printf("%d checks, %d failures\n", checksRun, checksFailed);
  return checksFailed == 0 ? 0 : 1;
}
