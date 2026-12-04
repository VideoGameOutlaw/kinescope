// Binary arithmetic coder with adaptive two-rate probability states (docs/BITSTREAM.md, section 3).
#pragma once
#include <cstddef>
#include <cstdint>
#include <vector>

namespace ks {

// Probability that the next bin is 0, kept as the mean of a fast and a slow estimator (15-bit).
struct Prob {
  uint16_t fast = 16384;
  uint16_t slow = 16384;
  uint32_t p0() const { return (static_cast<uint32_t>(fast) + slow) >> 1; }
  void update(int bin) {
    if (bin == 0) {
      fast = static_cast<uint16_t>(fast + ((32768u - fast) >> 4));
      slow = static_cast<uint16_t>(slow + ((32768u - slow) >> 7));
    } else {
      fast = static_cast<uint16_t>(fast - (fast >> 4));
      slow = static_cast<uint16_t>(slow - (slow >> 7));
    }
  }
};

class RangeEncoder {
 public:
  void encode(int bin, Prob& pr) {
    const uint32_t bound = (range_ >> 15) * pr.p0();
    if (bin == 0) {
      range_ = bound;
    } else {
      low_ += bound;
      range_ -= bound;
    }
    pr.update(bin);
    normalize();
  }
  void bypass(int bin) {
    range_ >>= 1;
    if (bin) low_ += range_;
    normalize();
  }
  // Ends the payload; afterwards out() holds every byte the decoder needs.
  void finish() {
    for (int i = 0; i < 5; ++i) shift_low();
  }
  const std::vector<uint8_t>& out() const { return out_; }
  // Bytes already committed plus pending ones, for bit accounting.
  uint64_t bytes_so_far() const { return out_.size() + cache_size_; }

 private:
  void normalize() {
    while (range_ < (1u << 24)) {
      range_ <<= 8;
      shift_low();
    }
  }
  void shift_low() {
    if (static_cast<uint32_t>(low_) < 0xFF000000u || (low_ >> 32) != 0) {
      const uint8_t carry = static_cast<uint8_t>(low_ >> 32);
      uint8_t temp = cache_;
      do {
        out_.push_back(static_cast<uint8_t>(temp + carry));
        temp = 0xFF;
      } while (--cache_size_ != 0);
      cache_ = static_cast<uint8_t>(low_ >> 24);
    }
    ++cache_size_;
    low_ = (low_ & 0x00FFFFFFu) << 8;
  }
  uint64_t low_ = 0;
  uint32_t range_ = 0xFFFFFFFFu;
  uint8_t cache_ = 0;
  uint64_t cache_size_ = 1;
  std::vector<uint8_t> out_;
};

class RangeDecoder {
 public:
  RangeDecoder(const uint8_t* data, size_t size) : data_(data), size_(size) {
    for (int i = 0; i < 5; ++i) code_ = (code_ << 8) | next_byte();
  }
  int decode(Prob& pr) {
    const uint32_t bound = (range_ >> 15) * pr.p0();
    int bin;
    if (code_ < bound) {
      range_ = bound;
      bin = 0;
    } else {
      code_ -= bound;
      range_ -= bound;
      bin = 1;
    }
    pr.update(bin);
    normalize();
    return bin;
  }
  int bypass() {
    range_ >>= 1;
    int bin = 0;
    if (code_ >= range_) {
      code_ -= range_;
      bin = 1;
    }
    normalize();
    return bin;
  }
  // Bytes read past the end of the payload (read as zero). Non-zero means truncated input.
  size_t overrun() const { return overrun_; }
  // Approximate bits consumed so far, for the per-macroblock analysis only.
  uint64_t bits_consumed() const {
    int lg = 0;
    for (uint32_t r = range_; r > 1; r >>= 1) ++lg;
    return static_cast<uint64_t>(pos_) * 8u - static_cast<uint64_t>(lg);
  }

 private:
  void normalize() {
    while (range_ < (1u << 24)) {
      range_ <<= 8;
      code_ = (code_ << 8) | next_byte();
    }
  }
  uint32_t next_byte() {
    if (pos_ < size_) return data_[pos_++];
    ++pos_;
    ++overrun_;
    return 0;
  }
  const uint8_t* data_;
  size_t size_;
  size_t pos_ = 0;
  size_t overrun_ = 0;
  uint32_t code_ = 0;
  uint32_t range_ = 0xFFFFFFFFu;
};

// Cost of coding a bin, in 1/256 bit, from the probability of that bin (15-bit). Integer only.
uint32_t bin_cost_q8(uint32_t p_of_bin);
// log2(x) in Q16 for x >= 1 (0 for x = 0), by repeated squaring of the mantissa. Integer only.
uint64_t log2_q16(uint32_t x);

// Counts the cost of bins instead of coding them; updates the probabilities like the coder.
class CostCounter {
 public:
  void encode(int bin, Prob& pr) {
    const uint32_t p0 = pr.p0();
    bits_q8_ += bin_cost_q8(bin == 0 ? p0 : 32768u - p0);
    pr.update(bin);
  }
  void bypass(int) { bits_q8_ += 256; }
  uint64_t bits_q8() const { return bits_q8_; }

 private:
  uint64_t bits_q8_ = 0;
};

}  // namespace ks
