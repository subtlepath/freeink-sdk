#pragma once

// FreeInk emulator — a resumable inflate, for the ROM's `tinfl_decompress`.
//
// Firmware hands the ROM a stream in whatever pieces it has, with whatever
// room it has for the output, so a decoder that wants the whole stream at once
// is no use. This one commits its position after each symbol: running out of
// input part-way through one rewinds to the last commit and asks for more.

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace freeink::sim::emu {

class Inflate {
 public:
  enum class Status { Done, NeedsInput, HasOutput, Failed };

  explicit Inflate(bool zlib) : zlib_(zlib), step_(zlib ? Step::ZlibHeader : Step::BlockHeader) {}

  void feed(const uint8_t* data, size_t length) { in_.insert(in_.end(), data, data + length); }
  // Bytes fed but not read yet. Once the stream is done, they are not part of it.
  size_t unused() const { return in_.size() - (bit_ + 7) / 8; }
  // Forgets them, for a caller that will feed them again. Returns how many.
  size_t giveBack() {
    const size_t count = unused();
    in_.resize(in_.size() - count);
    return count;
  }

  // Appends up to `room` bytes to `out`.
  Status run(std::vector<uint8_t>* out, size_t room) {
    size_t produced = 0;
    for (;;) {
      const size_t take = std::min(room - produced, window_.size() - emitted_);
      out->insert(out->end(), window_.begin() + static_cast<long>(emitted_),
                  window_.begin() + static_cast<long>(emitted_ + take));
      emitted_ += take;
      produced += take;
      if (emitted_ < window_.size()) return Status::HasOutput;
      if (window_.size() > 4 * kHistory) {
        window_.erase(window_.begin(), window_.end() - kHistory);
        emitted_ = window_.size();
      }
      if (step_ == Step::Done) return Status::Done;
      const size_t start = bit_;
      short_ = false;
      const bool ok = advance();
      if (short_) {
        bit_ = start;
        // Drop what has been consumed; the rest waits for the next piece.
        in_.erase(in_.begin(), in_.begin() + static_cast<long>(bit_ / 8));
        bit_ %= 8;
        return Status::NeedsInput;
      }
      if (!ok) return Status::Failed;
    }
  }

 private:
  enum class Step { ZlibHeader, BlockHeader, Stored, Symbols, Trailer, Done };
  static constexpr size_t kHistory = 32768;

  struct Huffman {
    uint16_t count[16] = {};
    uint16_t symbol[288] = {};

    void build(const uint8_t* lengths, int n) {
      std::fill(count, count + 16, 0);
      for (int i = 0; i < n; ++i) ++count[lengths[i]];
      count[0] = 0;
      uint16_t offset[16] = {};
      for (int i = 1; i < 15; ++i) offset[i + 1] = static_cast<uint16_t>(offset[i] + count[i]);
      for (int i = 0; i < n; ++i) {
        if (lengths[i]) symbol[offset[lengths[i]]++] = static_cast<uint16_t>(i);
      }
    }
  };

  uint32_t bits(int n) {
    uint32_t value = 0;
    for (int i = 0; i < n; ++i, ++bit_) {
      if (bit_ / 8 >= in_.size()) {
        short_ = true;
        return 0;
      }
      value |= static_cast<uint32_t>((in_[bit_ / 8] >> (bit_ % 8)) & 1) << i;
    }
    return value;
  }

  int decode(const Huffman& table) {
    int code = 0, first = 0, index = 0;
    for (int length = 1; length < 16; ++length) {
      code |= static_cast<int>(bits(1));
      if (short_) return -1;
      const int count = table.count[length];
      if (code - count < first) return table.symbol[index + (code - first)];
      index += count;
      first = (first + count) << 1;
      code <<= 1;
    }
    return -1;
  }

  // One step of the stream. False with `short_` clear means it is corrupt.
  bool advance() {
    switch (step_) {
      case Step::ZlibHeader: {
        const uint32_t cmf = bits(8), flags = bits(8);
        if (short_) return false;
        if ((cmf & 15) != 8 || (cmf * 256 + flags) % 31 || (flags & 32)) return false;
        step_ = Step::BlockHeader;
        return true;
      }
      case Step::BlockHeader: return blockHeader();
      case Step::Stored: {
        if (stored_ == 0) return endBlock();
        const uint32_t value = bits(8);
        if (short_) return false;
        window_.push_back(static_cast<uint8_t>(value));
        --stored_;
        return true;
      }
      case Step::Symbols: return symbol();
      case Step::Trailer:  // the Adler-32, which is not checked
        bit_ = (bit_ + 7) & ~static_cast<size_t>(7);
        bits(32);
        if (short_) return false;
        step_ = Step::Done;
        return true;
      case Step::Done: return true;
    }
    return false;
  }

  bool endBlock() {
    step_ = !final_ ? Step::BlockHeader : (zlib_ ? Step::Trailer : Step::Done);
    return true;
  }

  bool blockHeader() {
    const bool final = bits(1) != 0;
    const uint32_t type = bits(2);
    if (short_) return false;
    uint8_t lengths[320] = {};
    if (type == 0) {
      bit_ = (bit_ + 7) & ~static_cast<size_t>(7);
      const uint32_t length = bits(16), inverse = bits(16);
      if (short_) return false;
      if (length != (inverse ^ 0xFFFF)) return false;
      stored_ = length;
      step_ = Step::Stored;
    } else if (type == 1) {
      for (int i = 0; i < 288; ++i) lengths[i] = i < 144 ? 8 : i < 256 ? 9 : i < 280 ? 7 : 8;
      literals_.build(lengths, 288);
      std::fill(lengths, lengths + 30, 5);
      distances_.build(lengths, 30);
      step_ = Step::Symbols;
    } else if (type == 2) {
      static const uint8_t kOrder[19] = {16, 17, 18, 0, 8, 7, 9, 6, 10, 5, 11, 4, 12, 3, 13, 2, 14, 1, 15};
      const int literalCount = static_cast<int>(bits(5)) + 257;
      const int distanceCount = static_cast<int>(bits(5)) + 1;
      const int codeCount = static_cast<int>(bits(4)) + 4;
      for (int i = 0; i < codeCount; ++i) lengths[kOrder[i]] = static_cast<uint8_t>(bits(3));
      if (short_) return false;
      if (literalCount > 286 || distanceCount > 30) return false;
      Huffman codes;
      codes.build(lengths, 19);
      std::fill(lengths, lengths + 320, 0);
      for (int at = 0; at < literalCount + distanceCount;) {
        const int value = decode(codes);
        if (value < 0) return false;
        if (value < 16) {
          lengths[at++] = static_cast<uint8_t>(value);
          continue;
        }
        if (value == 16 && at == 0) return false;
        const uint8_t fill = value == 16 ? lengths[at - 1] : 0;
        const int repeat = value == 16   ? 3 + static_cast<int>(bits(2))
                           : value == 17 ? 3 + static_cast<int>(bits(3))
                                         : 11 + static_cast<int>(bits(7));
        if (short_ || at + repeat > literalCount + distanceCount) return false;
        for (int i = 0; i < repeat; ++i) lengths[at++] = fill;
      }
      literals_.build(lengths, literalCount);
      distances_.build(lengths + literalCount, distanceCount);
      step_ = Step::Symbols;
    } else {
      return false;
    }
    final_ = final;
    return true;
  }

  bool symbol() {
    static const uint16_t kLength[29] = {3,  4,  5,  6,  7,  8,  9,  10, 11,  13,  15,  17,  19,  23, 27,
                                         31, 35, 43, 51, 59, 67, 83, 99, 115, 131, 163, 195, 227, 258};
    static const uint8_t kLengthBits[29] = {0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2,
                                            2, 3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 5, 5, 0};
    static const uint16_t kDistance[30] = {1,   2,   3,   4,   5,   7,    9,    13,   17,   25,
                                           33,  49,  65,  97,  129, 193,  257,  385,  513,  769,
                                           1025, 1537, 2049, 3073, 4097, 6145, 8193, 12289, 16385, 24577};
    const int value = decode(literals_);
    if (value < 0) return false;
    if (value < 256) {
      window_.push_back(static_cast<uint8_t>(value));
      return true;
    }
    if (value == 256) return endBlock();
    if (value > 285) return false;
    const size_t length = kLength[value - 257] + bits(kLengthBits[value - 257]);
    const int code = short_ ? -1 : decode(distances_);
    if (code < 0 || code > 29) return false;
    const size_t distance = kDistance[code] + bits(code < 2 ? 0 : code / 2 - 1);
    if (short_ || distance > window_.size()) return false;
    for (size_t i = 0; i < length; ++i) window_.push_back(window_[window_.size() - distance]);
    return true;
  }

  bool zlib_;
  Step step_;
  bool final_ = false;
  bool short_ = false;  // the last read ran off the end of the input
  uint32_t stored_ = 0;
  Huffman literals_, distances_;
  std::vector<uint8_t> in_;
  size_t bit_ = 0;
  std::vector<uint8_t> window_;  // history, then what has not been emitted yet
  size_t emitted_ = 0;
};

}  // namespace freeink::sim::emu
