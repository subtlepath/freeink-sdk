#pragma once

// FreeInk emulator — the SHA family, one block at a time.
//
// The accelerator's registers hold the running state between blocks and the
// firmware saves and restores it, so what is needed is the compression
// function rather than a whole-message hash. State and blocks are in the byte
// order of a finished digest, which is also the order the registers use.

#include <cstddef>
#include <cstdint>
#include <cstring>

namespace freeink::sim::emu {

// As the accelerator's mode register numbers them.
enum ShaMode : uint32_t { kSha1 = 0, kSha224 = 1, kSha256 = 2, kSha384 = 3, kSha512 = 4 };

inline size_t shaBlockBytes(uint32_t mode) { return mode >= kSha384 ? 128 : 64; }

namespace sha_detail {

// The 64-bit constants; SHA-224 and SHA-256 use the top halves of the first 64.
inline constexpr uint64_t kRound[80] = {
    0x428a2f98d728ae22ULL, 0x7137449123ef65cdULL, 0xb5c0fbcfec4d3b2fULL, 0xe9b5dba58189dbbcULL,
    0x3956c25bf348b538ULL, 0x59f111f1b605d019ULL, 0x923f82a4af194f9bULL, 0xab1c5ed5da6d8118ULL,
    0xd807aa98a3030242ULL, 0x12835b0145706fbeULL, 0x243185be4ee4b28cULL, 0x550c7dc3d5ffb4e2ULL,
    0x72be5d74f27b896fULL, 0x80deb1fe3b1696b1ULL, 0x9bdc06a725c71235ULL, 0xc19bf174cf692694ULL,
    0xe49b69c19ef14ad2ULL, 0xefbe4786384f25e3ULL, 0x0fc19dc68b8cd5b5ULL, 0x240ca1cc77ac9c65ULL,
    0x2de92c6f592b0275ULL, 0x4a7484aa6ea6e483ULL, 0x5cb0a9dcbd41fbd4ULL, 0x76f988da831153b5ULL,
    0x983e5152ee66dfabULL, 0xa831c66d2db43210ULL, 0xb00327c898fb213fULL, 0xbf597fc7beef0ee4ULL,
    0xc6e00bf33da88fc2ULL, 0xd5a79147930aa725ULL, 0x06ca6351e003826fULL, 0x142929670a0e6e70ULL,
    0x27b70a8546d22ffcULL, 0x2e1b21385c26c926ULL, 0x4d2c6dfc5ac42aedULL, 0x53380d139d95b3dfULL,
    0x650a73548baf63deULL, 0x766a0abb3c77b2a8ULL, 0x81c2c92e47edaee6ULL, 0x92722c851482353bULL,
    0xa2bfe8a14cf10364ULL, 0xa81a664bbc423001ULL, 0xc24b8b70d0f89791ULL, 0xc76c51a30654be30ULL,
    0xd192e819d6ef5218ULL, 0xd69906245565a910ULL, 0xf40e35855771202aULL, 0x106aa07032bbd1b8ULL,
    0x19a4c116b8d2d0c8ULL, 0x1e376c085141ab53ULL, 0x2748774cdf8eeb99ULL, 0x34b0bcb5e19b48a8ULL,
    0x391c0cb3c5c95a63ULL, 0x4ed8aa4ae3418acbULL, 0x5b9cca4f7763e373ULL, 0x682e6ff3d6b2b8a3ULL,
    0x748f82ee5defb2fcULL, 0x78a5636f43172f60ULL, 0x84c87814a1f0ab72ULL, 0x8cc702081a6439ecULL,
    0x90befffa23631e28ULL, 0xa4506cebde82bde9ULL, 0xbef9a3f7b2c67915ULL, 0xc67178f2e372532bULL,
    0xca273eceea26619cULL, 0xd186b8c721c0c207ULL, 0xeada7dd6cde0eb1eULL, 0xf57d4f7fee6ed178ULL,
    0x06f067aa72176fbaULL, 0x0a637dc5a2c898a6ULL, 0x113f9804bef90daeULL, 0x1b710b35131c471bULL,
    0x28db77f523047d84ULL, 0x32caab7b40c72493ULL, 0x3c9ebe0a15c9bebcULL, 0x431d67c49c100d4cULL,
    0x4cc5d4becb3e42b6ULL, 0x597f299cfc657e2aULL, 0x5fcb6fab3ad6faecULL, 0x6c44198c4a475817ULL};
inline constexpr uint64_t kInit512[8] = {
    0x6a09e667f3bcc908ULL, 0xbb67ae8584caa73bULL, 0x3c6ef372fe94f82bULL, 0xa54ff53a5f1d36f1ULL,
    0x510e527fade682d1ULL, 0x9b05688c2b3e6c1fULL, 0x1f83d9abfb41bd6bULL, 0x5be0cd19137e2179ULL};
inline constexpr uint64_t kInit384[8] = {
    0xcbbb9d5dc1059ed8ULL, 0x629a292a367cd507ULL, 0x9159015a3070dd17ULL, 0x152fecd8f70e5939ULL,
    0x67332667ffc00b31ULL, 0x8eb44a8768581511ULL, 0xdb0c2e0d64f98fa7ULL, 0x47b5481dbefa4fa4ULL};

template <typename Word>
Word load(const uint8_t* at) {
  Word value = 0;
  for (size_t i = 0; i < sizeof(Word); ++i) value = static_cast<Word>(value << 8) | at[i];
  return value;
}
template <typename Word>
void store(uint8_t* at, Word value) {
  for (size_t i = sizeof(Word); i-- > 0; value = static_cast<Word>(value >> 8)) at[i] = static_cast<uint8_t>(value);
}
template <typename Word>
Word ror(Word value, int by) {
  return static_cast<Word>((value >> by) | (value << (sizeof(Word) * 8 - by)));
}

template <typename Word>
void sha2(uint8_t* state, const uint8_t* block) {
  constexpr bool wide = sizeof(Word) == 8;
  constexpr int rounds = wide ? 80 : 64;
  Word w[80];
  for (int i = 0; i < 16; ++i) w[i] = load<Word>(block + i * sizeof(Word));
  for (int i = 16; i < rounds; ++i) {
    const Word a = w[i - 15], b = w[i - 2];
    const Word s0 = wide ? ror(a, 1) ^ ror(a, 8) ^ (a >> 7) : ror(a, 7) ^ ror(a, 18) ^ (a >> 3);
    const Word s1 = wide ? ror(b, 19) ^ ror(b, 61 % (sizeof(Word) * 8)) ^ (b >> 6)
                         : ror(b, 17) ^ ror(b, 19) ^ (b >> 10);
    w[i] = w[i - 16] + s0 + w[i - 7] + s1;
  }
  Word v[8];
  for (int i = 0; i < 8; ++i) v[i] = load<Word>(state + i * sizeof(Word));
  for (int i = 0; i < rounds; ++i) {
    const Word e = v[4], a = v[0];
    const Word s1 = wide ? ror(e, 14) ^ ror(e, 18) ^ ror(e, 41 % (sizeof(Word) * 8))
                         : ror(e, 6) ^ ror(e, 11) ^ ror(e, 25);
    const Word s0 = wide ? ror(a, 28) ^ ror(a, 34 % (sizeof(Word) * 8)) ^ ror(a, 39 % (sizeof(Word) * 8))
                         : ror(a, 2) ^ ror(a, 13) ^ ror(a, 22);
    const Word k = static_cast<Word>(wide ? kRound[i] : kRound[i] >> 32);
    const Word t1 = v[7] + s1 + ((e & v[5]) ^ (~e & v[6])) + k + w[i];
    const Word t2 = s0 + ((a & v[1]) ^ (a & v[2]) ^ (v[1] & v[2]));
    for (int j = 7; j > 0; --j) v[j] = v[j - 1];
    v[4] += t1;
    v[0] = t1 + t2;
  }
  for (int i = 0; i < 8; ++i) store<Word>(state + i * sizeof(Word), load<Word>(state + i * sizeof(Word)) + v[i]);
}

inline void sha1(uint8_t* state, const uint8_t* block) {
  uint32_t w[80], v[5];
  for (int i = 0; i < 16; ++i) w[i] = load<uint32_t>(block + i * 4);
  for (int i = 16; i < 80; ++i) w[i] = ror(w[i - 3] ^ w[i - 8] ^ w[i - 14] ^ w[i - 16], 31);
  for (int i = 0; i < 5; ++i) v[i] = load<uint32_t>(state + i * 4);
  for (int i = 0; i < 80; ++i) {
    const uint32_t b = v[1], c = v[2], d = v[3];
    const uint32_t f = i < 20 ? (b & c) | (~b & d) : (i >= 40 && i < 60) ? (b & c) | (b & d) | (c & d) : b ^ c ^ d;
    static const uint32_t kConstant[4] = {0x5A827999, 0x6ED9EBA1, 0x8F1BBCDC, 0xCA62C1D6};
    const uint32_t next = ror(v[0], 27) + f + v[4] + kConstant[i / 20] + w[i];
    v[4] = d; v[3] = c; v[2] = ror(b, 2); v[1] = v[0]; v[0] = next;
  }
  for (int i = 0; i < 5; ++i) store<uint32_t>(state + i * 4, load<uint32_t>(state + i * 4) + v[i]);
}

}  // namespace sha_detail

// The state before the first block. `state` is 64 bytes.
inline void shaInit(uint32_t mode, uint8_t* state) {
  using namespace sha_detail;
  std::memset(state, 0, 64);
  if (mode == kSha1) {
    static const uint32_t kInit1[5] = {0x67452301, 0xEFCDAB89, 0x98BADCFE, 0x10325476, 0xC3D2E1F0};
    for (int i = 0; i < 5; ++i) store<uint32_t>(state + i * 4, kInit1[i]);
    return;
  }
  for (int i = 0; i < 8; ++i) {
    if (mode == kSha224) store<uint32_t>(state + i * 4, static_cast<uint32_t>(kInit384[i]));
    if (mode == kSha256) store<uint32_t>(state + i * 4, static_cast<uint32_t>(kInit512[i] >> 32));
    if (mode == kSha384) store<uint64_t>(state + i * 8, kInit384[i]);
    if (mode == kSha512) store<uint64_t>(state + i * 8, kInit512[i]);
  }
}

inline void shaBlock(uint32_t mode, uint8_t* state, const uint8_t* block) {
  if (mode == kSha1) sha_detail::sha1(state, block);
  else if (mode <= kSha256) sha_detail::sha2<uint32_t>(state, block);
  else sha_detail::sha2<uint64_t>(state, block);
}

}  // namespace freeink::sim::emu
