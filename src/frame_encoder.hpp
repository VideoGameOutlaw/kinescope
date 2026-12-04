// Encodes one picture: motion estimation, rate-distortion mode decision, coding, reconstruction.
#pragma once
#include <cstdint>
#include <vector>

#include "common.hpp"
#include "syntax.hpp"

namespace ks {

struct FrameEncodeParams {
  FrameType type = kFrameI;
  uint32_t poc = 0;
  int qp = 26;
  bool deblock = true;
  bool aq = false;          // per-macroblock quantiser from local variance
  bool fast = false;        // fewer candidates: no 8x8/16x8/8x16 inter, no intra 8x8
  const Picture* src = nullptr;   // coded size, edges replicated
  const Picture* ref0 = nullptr;  // P: unused; B: past anchor
  const Picture* ref1 = nullptr;  // P: reference; B: future anchor
};

struct FrameEncodeResult {
  std::vector<uint8_t> packet;  // frame header and payload, without the length prefix
  Picture recon;                // after deblocking
  std::vector<MbInfo> mbs;
};

void encode_frame(const FrameEncodeParams& p, FrameEncodeResult& out);

// Lagrange multipliers in 1/256 units: for SSD decisions and for SAD/SATD motion search.
int64_t lambda_ssd_q8(int qp);
int lambda_sad_q8(int qp);

}  // namespace ks
