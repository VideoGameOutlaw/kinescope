// Decoder fuzz target. With -DKS_LIBFUZZER it is a libFuzzer target; otherwise main() runs a
// deterministic mutation loop seeded from the conformance streams:
//   ks_fuzz <conformance-dir> [iterations] [seed]
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <utility>
#include <vector>

#include "src/decoder.hpp"
#include "src/media.hpp"

namespace {
size_t run_one(const uint8_t* data, size_t size) {
  ks::DecodeOptions opt;
  opt.max_luma_samples = 1 << 16;  // bound the work per input
  opt.max_frames = 64;
  size_t frames = 0;
  uint32_t check = 0;
  ks::decode_stream(data, size, [&](const ks::Picture& p, const ks::FrameInfo& f) {
    ++frames;
    check += p.p[0].px[0] + static_cast<uint32_t>(f.mbs.size());
  }, opt);
  return frames + (check & 1);
}
}  // namespace

extern "C" int LLVMFuzzerTestOneInput(const uint8_t* data, size_t size) {
  run_one(data, size);
  return 0;
}

#ifndef KS_LIBFUZZER
namespace {
struct Rng {
  uint64_t s;
  uint32_t next() {
    s ^= s << 13;
    s ^= s >> 7;
    s ^= s << 17;
    return static_cast<uint32_t>(s >> 7);
  }
  size_t below(size_t n) { return n ? next() % n : 0; }
};
}  // namespace

int main(int argc, char** argv) {
  if (argc < 2) {
    std::fprintf(stderr, "usage: ks_fuzz <conformance-dir> [iterations] [seed]\n");
    return 2;
  }
  const std::string dir = argv[1];
  const long iterations = argc > 2 ? std::strtol(argv[2], nullptr, 10) : 20000;
  Rng rng{argc > 3 ? std::strtoull(argv[3], nullptr, 10) : 1234567u};
  std::vector<std::vector<uint8_t>> corpus;
  std::vector<uint8_t> manifest;
  if (!ks::read_file(dir + "/manifest.txt", manifest)) return 2;
  std::string text(manifest.begin(), manifest.end());
  size_t pos = 0;
  while (pos < text.size()) {
    size_t end = text.find('\n', pos);
    if (end == std::string::npos) end = text.size();
    const std::string line = text.substr(pos, end - pos);
    pos = end + 1;
    if (line.empty() || line[0] == '#') continue;
    std::vector<uint8_t> s;
    if (ks::read_file(dir + "/" + line.substr(0, line.find(' ')), s)) corpus.push_back(s);
  }
  if (corpus.empty()) return 2;
  size_t frames = 0;
  for (long it = 0; it < iterations; ++it) {
    std::vector<uint8_t> d = corpus[rng.below(corpus.size())];
    const uint32_t ops = 1 + rng.next() % 6;
    for (uint32_t k = 0; k < ops && !d.empty(); ++k) {
      const uint32_t op = rng.next() % 9;
      if (op >= 6) {
        // Structure-aware: find the packets and change a frame header field, or duplicate or
        // swap whole packets, so the payloads stay intact and decode deep into the picture.
        std::vector<std::pair<size_t, size_t>> pk;  // start of the length field, total size
        for (size_t p = 16; p + 11 <= d.size();) {
          const size_t len = (size_t{d[p]} << 24) | (size_t{d[p + 1]} << 16) | (size_t{d[p + 2]} << 8) | d[p + 3];
          if (len < 7 || p + 4 + len > d.size()) break;
          pk.emplace_back(p, 4 + len);
          p += 4 + len;
        }
        if (pk.empty()) continue;
        const auto [at0, n0] = pk[rng.below(pk.size())];
        if (op == 6) {
          const uint32_t field = rng.next() % 4;
          if (field == 0) d[at0 + 4] = static_cast<uint8_t>(rng.next() % 3);         // type
          else if (field == 1) d[at0 + 8] = static_cast<uint8_t>(rng.next() % 24);   // low byte of poc
          else if (field == 2) d[at0 + 9] = static_cast<uint8_t>(rng.next() % 52);   // qp
          else d[at0 + 10] = static_cast<uint8_t>(rng.next() % 2);                   // deblocking flag
        } else if (op == 7) {
          const std::vector<uint8_t> copy(d.begin() + static_cast<std::ptrdiff_t>(at0),
                                          d.begin() + static_cast<std::ptrdiff_t>(at0 + n0));
          const size_t to = pk[rng.below(pk.size())].first;
          d.insert(d.begin() + static_cast<std::ptrdiff_t>(to), copy.begin(), copy.end());
        } else {
          const auto [at1, n1] = pk[rng.below(pk.size())];
          if (at1 <= at0) continue;
          std::vector<uint8_t> out(d.begin(), d.begin() + static_cast<std::ptrdiff_t>(at0));
          out.insert(out.end(), d.begin() + static_cast<std::ptrdiff_t>(at1), d.begin() + static_cast<std::ptrdiff_t>(at1 + n1));
          out.insert(out.end(), d.begin() + static_cast<std::ptrdiff_t>(at0 + n0), d.begin() + static_cast<std::ptrdiff_t>(at1));
          out.insert(out.end(), d.begin() + static_cast<std::ptrdiff_t>(at0), d.begin() + static_cast<std::ptrdiff_t>(at0 + n0));
          out.insert(out.end(), d.begin() + static_cast<std::ptrdiff_t>(at1 + n1), d.end());
          d = std::move(out);
        }
        continue;
      }
      const size_t at = rng.below(d.size());
      if (op == 0) {
        d[at] ^= static_cast<uint8_t>(1u << (rng.next() % 8));
      } else if (op == 1) {
        d[at] = static_cast<uint8_t>(rng.next());
      } else if (op == 2) {
        d.resize(at);
      } else if (op == 3) {
        const size_t n = 1 + rng.below(64);
        d.erase(d.begin() + static_cast<std::ptrdiff_t>(at), d.begin() + static_cast<std::ptrdiff_t>(at + n < d.size() ? at + n : d.size()));
      } else if (op == 4) {
        const size_t n = 1 + rng.below(32);
        for (size_t i = 0; i < n; ++i) d.insert(d.begin() + static_cast<std::ptrdiff_t>(at), static_cast<uint8_t>(rng.next()));
      } else {
        const std::vector<uint8_t>& o = corpus[rng.below(corpus.size())];
        const size_t from = rng.below(o.size());
        d.resize(at);
        d.insert(d.end(), o.begin() + static_cast<std::ptrdiff_t>(from), o.end());
      }
    }
    frames += run_one(d.data(), d.size());
  }
  std::printf("fuzz: %ld inputs decoded without a fault (%zu frames)\n", iterations, frames);
  return 0;
}
#endif
