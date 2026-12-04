// Basic types shared by the encoder and the decoder.
#pragma once
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <vector>

namespace ks {

inline int clip3(int lo, int hi, int v) { return v < lo ? lo : (v > hi ? hi : v); }
inline uint8_t clip8(int v) { return static_cast<uint8_t>(v < 0 ? 0 : (v > 255 ? 255 : v)); }
inline int iabs(int v) { return v < 0 ? -v : v; }

struct Plane {
  int w = 0, h = 0;
  std::vector<uint8_t> px;
  void alloc(int width, int height, uint8_t fill = 128) {
    w = width;
    h = height;
    px.assign(static_cast<size_t>(w) * static_cast<size_t>(h), fill);
  }
  uint8_t* row(int y) { return px.data() + static_cast<size_t>(y) * static_cast<size_t>(w); }
  const uint8_t* row(int y) const { return px.data() + static_cast<size_t>(y) * static_cast<size_t>(w); }
  uint8_t at(int x, int y) const { return px[static_cast<size_t>(y) * static_cast<size_t>(w) + static_cast<size_t>(x)]; }
  // Sample with coordinates clamped into the plane: the reference for motion compensation.
  uint8_t clamped(int x, int y) const { return at(clip3(0, w - 1, x), clip3(0, h - 1, y)); }
};

// A YUV 4:2:0 picture. Luma is w x h, chroma (w/2) x (h/2).
struct Picture {
  Plane p[3];
  int width() const { return p[0].w; }
  int height() const { return p[0].h; }
  void alloc(int w, int h, uint8_t fill = 128) {
    p[0].alloc(w, h, fill);
    p[1].alloc(w / 2, h / 2, 128);
    p[2].alloc(w / 2, h / 2, 128);
  }
};

struct Mv {
  int16_t x = 0, y = 0;
  bool operator==(const Mv& o) const { return x == o.x && y == o.y; }
};

enum FrameType : uint8_t { kFrameI = 0, kFrameP = 1, kFrameB = 2 };

// Macroblock kinds, as recorded for analysis and deblocking.
enum MbKind : uint8_t {
  kMbSkip = 0,   // P skip or B direct without residual
  kMbInter16 = 1,
  kMbInter16x8 = 2,
  kMbInter8x16 = 3,
  kMbInter8x8 = 4,
  kMbIntra16 = 5,
  kMbIntra8 = 6,
  kMbIntra4 = 7,
};

// Everything later macroblocks, the deblocking filter and the analysis need to know
// about a decoded macroblock.
struct MbInfo {
  uint8_t kind = kMbSkip;
  bool intra = false;
  bool skip = false;
  bool t8 = false;       // 8x8 luma transform
  uint8_t qp = 0;
  uint8_t cbp = 0;       // bits 0-3 luma 8x8 quadrants, bit 4 Cb, bit 5 Cr
  uint16_t nz4 = 0;      // luma 4x4 blocks (raster, 4 per row) with non-zero coefficients
  int8_t imode[16] = {}; // luma intra mode per 4x4 block (raster); -1 when not intra
  uint8_t use[4] = {};   // per 8x8 block (raster): bit 0 list 0, bit 1 list 1
  Mv mv[4][2];           // per 8x8 block and list, quarter-pel luma units
  uint32_t bits = 0;     // approximate bits spent (analysis only)
};

}  // namespace ks
