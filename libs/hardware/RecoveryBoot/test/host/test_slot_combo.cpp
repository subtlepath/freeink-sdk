// The recovery hatch, slot-only (checkSlotCombo): held at reset it selects OTA slot 0 and nothing
// else. Whatever sits on the card (the very path a firmware once gave the flashing overload, a
// root update.bin), no card is mounted, no file looked up or flashed, no app partition erased or
// written: only otadata. The flashing overload is run once beside it, to show what it would do.
#include <cstdio>
#include <cstdlib>

#include "RecoveryBoot.h"
#include "esp_rom_crc.h"
#include "fake.h"

namespace freeink {
namespace firmware {
// the flasher, counted (FirmwareFlasher.cpp is never compiled here)
Result flashFromSdPath(const char*, ProgressCb, void*, bool) {
  ++fake::world().flashes;
  return Result::OK;
}
}  // namespace firmware
}  // namespace freeink

namespace {

int failures = 0;
#define CHECK(c)                                                       \
  do {                                                                 \
    if (!(c)) {                                                        \
      ++failures;                                                      \
      fprintf(stderr, "  FAIL %s (%s:%d)\n", #c, __FILE__, __LINE__); \
    }                                                                  \
  } while (0)

// the slot otadata selects: the valid entry with the highest sequence, (seq - 1) % 2
int selected() {
  int best = -1;
  uint32_t seq = 0;
  for (int i = 0; i < 2; ++i) {
    uint32_t s, crc;
    memcpy(&s, fake::world().otadata.data() + i * 0x1000, 4);
    memcpy(&crc, fake::world().otadata.data() + i * 0x1000 + 28, 4);
    if (s == 0xFFFFFFFFu || crc != esp_rom_crc32_le(UINT32_MAX, reinterpret_cast<const uint8_t*>(&s), 4)) continue;
    if (best < 0 || s > seq) best = static_cast<int>((s - 1) % 2), seq = s;
  }
  return best;
}

// a reader running lila from slot 1, stock (or the first lila) in slot 0, the keys held
void setup(bool held = true) {
  fake::reset();
  auto& w = fake::world();
  w.slot0[0] = 0xE9;
  w.slot1[0] = 0xE9;
  w.running = 1;
  w.files = {"/lila/.no-such-update", "/update.bin", "/lila/update.lilafw"};
  if (held) w.held = {InputManager::BTN_BACK, InputManager::BTN_UP};
}

bool slotCombo() {
  try {
    freeink::recovery::checkSlotCombo(InputManager::BTN_BACK, InputManager::BTN_UP);
  } catch (fake::Restarted&) {
    return true;
  }
  return false;
}

void untouched(const char* what) {
  const auto& w = fake::world();
  fprintf(stderr, "  %s\n", what);
  CHECK(w.appErases == 0);
  CHECK(w.appWrites == 0);
  CHECK(w.sdBegins == 0);
  CHECK(w.sdLookups == 0);
  CHECK(w.sdRenames == 0);
  CHECK(w.flashes == 0);
}

}  // namespace

int main() {
  setup();
  CHECK(slotCombo());
  CHECK(selected() == 0);
  untouched("slot 1, the sentinel and a root update.bin on the card: slot 0 selected, nothing flashed");

  setup();
  fake::world().card = false;
  CHECK(slotCombo());
  CHECK(selected() == 0);
  untouched("no card: slot 0 selected all the same");

  setup();
  fake::world().running = 0;
  CHECK(!slotCombo());
  CHECK(fake::world().otadataWrites == 0 && fake::world().otadataErases == 0);
  untouched("already in slot 0: no change, no restart");

  setup();
  fake::world().slot0[0] = 0xFF;
  CHECK(!slotCombo());
  CHECK(fake::world().otadataWrites == 0);
  untouched("slot 0 empty: nothing selected");

  setup(false);
  CHECK(!slotCombo());
  CHECK(fake::world().otadataWrites == 0);
  untouched("keys not held: nothing");

  setup();
  fake::world().held = {InputManager::BTN_BACK};
  CHECK(!slotCombo());
  untouched("one key of two: nothing");

  // beside it, the overload lila used to call: a file at its "no such" path is flashed unasked
  setup();
  freeink::recovery::SdUpdateOptions hatch;
  hatch.path = "/lila/.no-such-update";
  try {
    freeink::recovery::checkBootCombo(hatch);
  } catch (fake::Restarted&) {
  }
  CHECK(fake::world().flashes == 1);
  fprintf(stderr, "  the flashing overload, for contrast: flashes %d\n", fake::world().flashes);

  fprintf(stderr, failures ? "RecoveryBoot slot combo: %d failed\n" : "RecoveryBoot slot combo: ok\n", failures);
  return failures ? 1 : 0;
}
