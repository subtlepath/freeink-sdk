#pragma once
#include "fake.h"
struct BoardConfig {
  static void holdPowerRails() { ++fake::world().rails; }
  static void releaseSdRail() {}
};
