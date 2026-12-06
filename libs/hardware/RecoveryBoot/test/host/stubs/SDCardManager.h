#pragma once
#include "fake.h"
struct FakeSd {
  bool begin() {
    ++fake::world().sdBegins;
    return fake::world().card;
  }
  bool exists(const char* p) {
    ++fake::world().sdLookups;
    return fake::world().card && fake::world().files.count(p) > 0;
  }
  bool remove(const char*) { return true; }
  bool rename(const char*, const char*) {
    ++fake::world().sdRenames;
    return true;
  }
};
inline FakeSd SdMan;
