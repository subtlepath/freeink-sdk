// fake.h — the world RecoveryBoot sees on the host: two app slots and otadata in memory, a card
// that counts every touch, the keys held, and esp_restart() as an exception.
#pragma once

#include <cstdint>
#include <cstring>
#include <set>
#include <string>
#include <vector>

namespace fake {

struct Restarted {};

struct World {
  // flash: ota_0, ota_1 (first byte 0xE9 when an app is there), otadata (two 4 KB sectors)
  std::vector<uint8_t> slot0 = std::vector<uint8_t>(64, 0xFF), slot1 = std::vector<uint8_t>(64, 0xFF);
  std::vector<uint8_t> otadata = std::vector<uint8_t>(0x2000, 0xFF);
  int running = 1;  // which slot runs
  bool card = true;
  std::set<std::string> files;
  std::set<int> held;  // InputManager button indices
  // what was touched
  int appErases = 0, appWrites = 0, otadataWrites = 0, otadataErases = 0;
  int sdBegins = 0, sdLookups = 0, sdRenames = 0, flashes = 0, rails = 0;
};

inline World& world() {
  static World w;
  return w;
}

inline void reset() { world() = World(); }

}  // namespace fake
