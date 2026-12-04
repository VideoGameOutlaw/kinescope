#include "syntax.hpp"

#include <cstdint>
#include <vector>

namespace ks {

namespace {
void put16(std::vector<uint8_t>& o, int v) {
  o.push_back(static_cast<uint8_t>(v >> 8));
  o.push_back(static_cast<uint8_t>(v));
}
int get16(const uint8_t* d) { return (d[0] << 8) | d[1]; }
// Mode used for a neighbouring 4x4 block in most_probable_mode: its own mode when intra, else 1.
// Kept out of line so the compiler cannot fold the "< 0" test into the following minimum.
[[gnu::noinline]] int mpm_neighbour(int8_t mode) { return mode < 0 ? 1 : static_cast<int>(mode); }
}  // namespace

void write_seq_header(const SeqHeader& h, std::vector<uint8_t>& out) {
  const char* magic = "KNSC";
  for (int i = 0; i < 4; ++i) out.push_back(static_cast<uint8_t>(magic[i]));
  out.push_back(kVersion);
  out.push_back(0);
  put16(out, h.width);
  put16(out, h.height);
  put16(out, h.fps_num);
  put16(out, h.fps_den);
  put16(out, 0);
}

bool parse_seq_header(const uint8_t* d, size_t size, SeqHeader& h) {
  if (size < static_cast<size_t>(kSeqHeaderBytes)) return false;
  if (d[0] != 'K' || d[1] != 'N' || d[2] != 'S' || d[3] != 'C' || d[4] != kVersion) return false;
  h.width = get16(d + 6);
  h.height = get16(d + 8);
  h.fps_num = get16(d + 10);
  h.fps_den = get16(d + 12);
  if (h.width < 2 || h.height < 2 || (h.width & 1) || (h.height & 1)) return false;
  if (h.width > kMaxDimension || h.height > kMaxDimension) return false;
  if (h.coded_width() * h.coded_height() > kMaxLumaSamples) return false;
  if (h.fps_num == 0 || h.fps_den == 0) return false;
  return true;
}

void write_frame_header(const FrameHeader& h, std::vector<uint8_t>& out) {
  out.push_back(static_cast<uint8_t>(h.type));
  for (int s = 24; s >= 0; s -= 8) out.push_back(static_cast<uint8_t>(h.poc >> s));
  out.push_back(static_cast<uint8_t>(h.qp));
  out.push_back(h.deblock ? 0 : 1);
}

bool parse_frame_header(const uint8_t* d, size_t size, FrameHeader& h) {
  if (size < static_cast<size_t>(kFrameHeaderBytes)) return false;
  if (d[0] > kFrameB || d[5] > 51 || d[6] > 1) return false;
  h.type = static_cast<FrameType>(d[0]);
  h.poc = (static_cast<uint32_t>(d[1]) << 24) | (static_cast<uint32_t>(d[2]) << 16) |
          (static_cast<uint32_t>(d[3]) << 8) | d[4];
  h.qp = d[5];
  h.deblock = d[6] == 0;
  return true;
}

int sig_ctx(int cat, int i) { return cat == kCatLuma8 ? (i >> 2) : i; }

int part_count(int kind) {
  switch (kind) {
    case kMbInter16x8:
    case kMbInter8x16:
      return 2;
    case kMbInter8x8:
      return 4;
    default:
      return 1;
  }
}

PartRect part_rect(int kind, int i) {
  switch (kind) {
    case kMbInter16x8:
      return {0, i, 2, 1};
    case kMbInter8x16:
      return {i, 0, 1, 2};
    case kMbInter8x8:
      return {i & 1, i >> 1, 1, 1};
    default:
      return {0, 0, 2, 2};
  }
}

bool MbGrid::b8_available(int gx, int gy, int mbx, int mby, int first_b8) const {
  if (gx < 0 || gy < 0 || gx >= 2 * mbw || gy >= 2 * mbh) return false;
  const int idx = (gy >> 1) * mbw + (gx >> 1), cur = mby * mbw + mbx;
  if (idx != cur) return idx < cur;
  return (gy & 1) * 2 + (gx & 1) < first_b8;
}

Mv MbGrid::predict_mv(int mbx, int mby, const PartRect& r, int list) const {
  const int gx = mbx * 2 + r.x, gy = mby * 2 + r.y, first = r.y * 2 + r.x;
  int cx = gx + r.w, cy = gy - 1;
  if (!b8_available(cx, cy, mbx, mby, first)) {
    cx = gx - 1;
    cy = gy - 1;
  }
  const int nx[3] = {gx - 1, gx, cx}, ny[3] = {gy, gy - 1, cy};
  Mv cand[3];
  int usable = 0, last = 0;
  for (int k = 0; k < 3; ++k) {
    if (!b8_available(nx[k], ny[k], mbx, mby, first)) continue;
    const MbInfo& m = at(nx[k] >> 1, ny[k] >> 1);
    const int b = (ny[k] & 1) * 2 + (nx[k] & 1);
    if (!((m.use[b] >> list) & 1)) continue;
    cand[k] = m.mv[b][list];
    ++usable;
    last = k;
  }
  if (usable == 0) return Mv{};
  if (usable == 1) return cand[last];
  auto med = [](int a, int b, int c) { return a > b ? (b > c ? b : (a > c ? c : a)) : (a > c ? a : (b > c ? c : b)); };
  Mv m;
  m.x = static_cast<int16_t>(med(cand[0].x, cand[1].x, cand[2].x));
  m.y = static_cast<int16_t>(med(cand[0].y, cand[1].y, cand[2].y));
  return m;
}

int MbGrid::most_probable_mode(int mbx, int mby, int x4, int y4) const {
  // A neighbour that is unavailable or not intra counts as mode 1 (DC). Each neighbour is mapped
  // through mpm_neighbour() before the minimum is taken. GCC 15.2 at -O2 (tree PRE) miscompiled the
  // earlier in-place form `if (b < 0) b = 1;` into `b <= 0`, turning a planar (0) neighbour into DC.
  int a = 1, b = 1;
  if (x4 > 0)
    a = mpm_neighbour(at(mbx, mby).imode[y4 * 4 + x4 - 1]);
  else if (mbx > 0)
    a = mpm_neighbour(at(mbx - 1, mby).imode[y4 * 4 + 3]);
  if (y4 > 0)
    b = mpm_neighbour(at(mbx, mby).imode[(y4 - 1) * 4 + x4]);
  else if (mby > 0)
    b = mpm_neighbour(at(mbx, mby - 1).imode[12 + x4]);
  return a < b ? a : b;
}

int MbGrid::skip_ctx(int mbx, int mby) const {
  int n = 0;
  if (mbx > 0 && at(mbx - 1, mby).skip) ++n;
  if (mby > 0 && at(mbx, mby - 1).skip) ++n;
  return n;
}

int MbGrid::cbp_ctx(int mbx, int mby, int q, uint8_t cur) const {
  int a = 0, b = 0;
  if (q & 1)
    a = (cur >> (q - 1)) & 1;
  else if (mbx > 0)
    a = (at(mbx - 1, mby).cbp >> (q + 1)) & 1;
  if (q & 2)
    b = (cur >> (q - 2)) & 1;
  else if (mby > 0)
    b = (at(mbx, mby - 1).cbp >> (q + 2)) & 1;
  return a + 2 * b;
}

Mv clamp_mv(int x, int y) {
  Mv m;
  m.x = static_cast<int16_t>(clip3(-kMvLimit - 1, kMvLimit, x));
  m.y = static_cast<int16_t>(clip3(-kMvLimit - 1, kMvLimit, y));
  return m;
}

}  // namespace ks
