#include "rangecoder.hpp"

#include <array>
#include <cstdint>

namespace ks {

uint64_t log2_q16(uint32_t x) {
  if (x == 0) return 0;
  int ip = 0;
  while ((x >> ip) > 1) ++ip;
  // Mantissa m in [1, 2) as Q30.
  uint64_t m = (static_cast<uint64_t>(x) << 30) >> ip;
  uint64_t frac = 0;
  for (int bit = 15; bit >= 0; --bit) {
    m = (m * m) >> 30;
    if (m >= (2ull << 30)) {
      m >>= 1;
      frac |= 1ull << bit;
    }
  }
  return (static_cast<uint64_t>(ip) << 16) | frac;
}

namespace {

std::array<uint16_t, 129> make_table() {
  std::array<uint16_t, 129> t{};
  for (int i = 0; i <= 128; ++i) {
    // Probability at the centre of bucket i, in 1/32768.
    const uint32_t p = i == 0 ? 64 : (i == 128 ? 32704 : static_cast<uint32_t>(i) * 256);
    const uint64_t c = ((15ull << 16) - log2_q16(p)) >> 8;
    t[i] = static_cast<uint16_t>(c);
  }
  return t;
}
const std::array<uint16_t, 129> kCost = make_table();
}  // namespace

uint32_t bin_cost_q8(uint32_t p) {
  if (p > 32768) p = 32768;
  return kCost[(p + 128) >> 8];
}

}  // namespace ks
