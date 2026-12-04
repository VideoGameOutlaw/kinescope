// Shared definitions of the bitstream: headers, context sets, and the derivations both sides
// must agree on (motion vector prediction, most probable intra mode, context selection).
#pragma once
#include <cstddef>
#include <cstdint>
#include <vector>

#include "common.hpp"
#include "rangecoder.hpp"

namespace ks {

constexpr uint8_t kVersion = 1;
constexpr int kSeqHeaderBytes = 16;
constexpr int kFrameHeaderBytes = 7;
constexpr int kMaxDimension = 4096;
constexpr int kMaxLumaSamples = 1 << 22;
constexpr int kMvLimit = 8191;  // motion vector components are clamped to [-8192, 8191]

struct SeqHeader {
  int width = 0, height = 0;  // display size, even
  int fps_num = 25, fps_den = 1;
  int coded_width() const { return (width + 15) & ~15; }
  int coded_height() const { return (height + 15) & ~15; }
};

struct FrameHeader {
  FrameType type = kFrameI;
  uint32_t poc = 0;  // display index
  int qp = 26;
  bool deblock = true;
};

void write_seq_header(const SeqHeader& h, std::vector<uint8_t>& out);
// Returns false if the header is malformed or exceeds the limits.
bool parse_seq_header(const uint8_t* data, size_t size, SeqHeader& h);
void write_frame_header(const FrameHeader& h, std::vector<uint8_t>& out);
bool parse_frame_header(const uint8_t* data, size_t size, FrameHeader& h);

// Coefficient block categories.
enum BlockCat { kCatLuma4 = 0, kCatLuma8 = 1, kCatChroma = 2 };

// Every adaptive probability. All are reset to 1/2 at the start of each frame.
struct Contexts {
  Prob skip[2][3];   // [P or B][number of skipped neighbours]
  Prob intra[2];     // [P or B]
  Prob itype[2];     // intra16 / intra8 / intra4 bins
  Prob mpm;
  Prob cmode[2];
  Prob ppart[3];     // P partition bins
  Prob bpart[2];     // B partition bins
  Prob bdir[2];      // B prediction direction bins
  Prob mvd[2][5];    // [component][0: non-zero, 1..4: magnitude bins]
  Prob t8;
  Prob cbp[4];       // luma quadrant bit, by left/above neighbours
  Prob cbpc[2];      // chroma plane bits
  Prob dqp[2];
  Prob cbf[2];       // 4x4 block flag: luma, chroma
  Prob sig[3][16];
  Prob last[3][16];
  Prob gt1[3][5];
  Prob lvl[3][5];
};

int sig_ctx(int cat, int i);  // context index of scan position i

// Partition shapes in 8x8 units: x, y, width, height for each partition.
struct PartRect {
  int x, y, w, h;
};
int part_count(int kind);
PartRect part_rect(int kind, int index);

// Neighbourhood derivations over the macroblock array of the picture being decoded.
struct MbGrid {
  MbInfo* mbs;
  int mbw, mbh;
  MbInfo& at(int mbx, int mby) const { return mbs[mby * mbw + mbx]; }
  // Is the 8x8 block (global 8x8 coordinates) decoded before partition starting at block
  // (cur_b8x, cur_b8y) of macroblock (mbx, mby)?
  bool b8_available(int gx, int gy, int mbx, int mby, int first_b8) const;
  Mv predict_mv(int mbx, int mby, const PartRect& r, int list) const;
  int most_probable_mode(int mbx, int mby, int x4, int y4) const;
  int skip_ctx(int mbx, int mby) const;
  int cbp_ctx(int mbx, int mby, int quadrant, uint8_t cur_cbp) const;
};

Mv clamp_mv(int x, int y);

}  // namespace ks
