// Sequence-level encoder: lookahead, scene cuts, GOP structure with B-frame reordering, and
// rate control (constant QP, CRF-like constant quality, 1-pass average bitrate with a VBV buffer).
// All decisions use integer arithmetic, so the output is identical on every platform.
#pragma once
#include <cstddef>
#include <cstdint>
#include <vector>

#include "common.hpp"

namespace ks {

struct EncoderConfig {
  int qp = 27;            // constant QP of P-frames (I: -3, B: +2) when neither crf nor bitrate is set
  int crf = -1;           // >= 0: constant-quality mode around this QP
  int bitrate_kbps = 0;   // > 0: average bitrate mode
  int vbv_kbits = 0;      // VBV buffer size; 0 means one second of the bitrate
  int bframes = 2;        // B-frames between anchors
  int keyint = 60;        // maximum distance between I-frames (1 = intra-only)
  bool scenecut = true;
  bool deblock = true;
  bool aq = false;
  bool fast = false;
};

struct FrameStat {
  uint32_t poc = 0;
  uint8_t type = 0;
  int qp = 0;
  size_t bytes = 0;
  int64_t vbv_fill = 0;  // bits in the VBV buffer after this frame (bitrate mode only)
};

struct EncodeResult {
  std::vector<uint8_t> stream;
  std::vector<Picture> recon;   // display order, display size, exactly what a decoder outputs
  std::vector<FrameStat> stats; // decode order
  int vbv_underflows = 0;
};

// Lookahead costs on a half-resolution luma copy: intra cost and cost against the previous frame.
struct FrameCost {
  int64_t intra = 0;
  int64_t inter = 0;
  int64_t inter_dc = 0;  // inter with each block's mean difference removed (fade-tolerant)
};
std::vector<FrameCost> analyse_costs(const std::vector<Picture>& frames);
std::vector<uint8_t> detect_scene_cuts(const std::vector<FrameCost>& costs);
// Frame types in display order and the coding order, from cuts and the GOP settings.
void plan_gop(const std::vector<uint8_t>& cuts, int bframes, int keyint, std::vector<uint8_t>& types,
              std::vector<int>& order);

EncodeResult encode_sequence(const std::vector<Picture>& frames, int fps_num, int fps_den, const EncoderConfig& cfg);

}  // namespace ks
