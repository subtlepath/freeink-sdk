// The SHA accelerator's compression functions, against published digests.
#undef NDEBUG
#include "../emu/Sha.h"
#include <cassert>
#include <iostream>
#include <string>
#include <vector>

using namespace freeink::sim::emu;

static std::string digest(uint32_t mode, const std::string& text, size_t length) {
  const size_t size = shaBlockBytes(mode);
  std::vector<uint8_t> data(text.begin(), text.end());
  data.push_back(0x80);
  while (data.size() % size != size - 8) data.push_back(0);
  for (int i = 7; i >= 0; --i) data.push_back(static_cast<uint8_t>((text.size() * 8) >> (i * 8)));
  uint8_t state[64];
  shaInit(mode, state);
  for (size_t at = 0; at < data.size(); at += size) shaBlock(mode, state, data.data() + at);
  std::string out;
  for (size_t i = 0; i < length; ++i) {
    out += "0123456789abcdef"[state[i] >> 4];
    out += "0123456789abcdef"[state[i] & 15];
  }
  return out;
}

int main(int argc, char** argv) {
  assert(digest(kSha256, "abc", 32) == "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");
  if (argc > 1) {  // printed for comparison with another implementation
    static const size_t kLength[5] = {20, 28, 32, 48, 64};
    for (uint32_t mode = 0; mode < 5; ++mode) std::cout << digest(mode, argv[1], kLength[mode]) << "\n";
    return 0;
  }
  assert(digest(kSha1, "abc", 20) == "a9993e364706816aba3e25717850c26c9cd0d89d");
  assert(digest(kSha224, "abc", 28) == "23097d223405d8228642a477bda255b32aadbce4bda0b3f7e36c9da7");
  assert(digest(kSha512, "abc", 64).substr(0, 32) == "ddaf35a193617abacc417349ae204131");
  assert(digest(kSha384, "abc", 48).substr(0, 32) == "cb00753f45a35e8bb5a03d699ac65007");
  std::cout << "sha: ok\n";
}
