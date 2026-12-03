// The ROM's inflate, fed and drained in small pieces. Compares against zlib.
#undef NDEBUG
#include "../emu/Inflate.h"
#include <cassert>
#include <iostream>
#include <zlib.h>

using namespace freeink::sim::emu;

int main() {
  std::vector<uint8_t> plain;
  uint32_t random = 1;
  for (int i = 0; i < 300000; ++i) {
    random = random * 1103515245u + 12345u;
    // Text-like, then noise, then a long run: dynamic, stored and fixed blocks.
    plain.push_back(i < 150000 ? "the quick brown fox "[(random >> 16) % 20] : i < 220000 ? random >> 24 : 'x');
  }
  for (int level : {0, 1, 9}) {
    for (int wrap : {15, -15}) {
      for (size_t piece : {1u, 777u, 400000u}) {
        z_stream z{};
        assert(deflateInit2(&z, level, Z_DEFLATED, wrap, 8, Z_DEFAULT_STRATEGY) == Z_OK);
        std::vector<uint8_t> packed(deflateBound(&z, plain.size()));
        z.next_in = plain.data(); z.avail_in = static_cast<uInt>(plain.size());
        z.next_out = packed.data(); z.avail_out = static_cast<uInt>(packed.size());
        assert(deflate(&z, Z_FINISH) == Z_STREAM_END);
        packed.resize(z.total_out);
        deflateEnd(&z);
        packed.insert(packed.end(), {1, 2, 3});  // what follows the stream is not part of it

        Inflate inflate(wrap > 0);
        std::vector<uint8_t> out;
        size_t fed = 0;
        Inflate::Status status;
        while ((status = inflate.run(&out, 1000)) != Inflate::Status::Done) {
          assert(status != Inflate::Status::Failed);
          if (status != Inflate::Status::NeedsInput) continue;
          const size_t take = std::min(piece, packed.size() - fed);
          assert(take);
          inflate.feed(packed.data() + fed, take);
          fed += take;
        }
        assert(out == plain && fed - inflate.unused() == packed.size() - 3);
      }
    }
  }
  const uint8_t bad[] = {0x07, 0xFF, 0xFF};
  Inflate inflate(false);
  inflate.feed(bad, sizeof(bad));
  std::vector<uint8_t> out;
  assert(inflate.run(&out, 10) == Inflate::Status::Failed);
  std::cout << "inflate: ok\n";
}
