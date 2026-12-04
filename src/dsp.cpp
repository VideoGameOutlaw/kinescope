#include "dsp.hpp"

#include <cstdint>
#include <cstdlib>

namespace ks {

const uint8_t kScan4[16] = {0, 1, 4, 8, 5, 2, 3, 6, 9, 12, 13, 10, 7, 11, 14, 15};
const uint8_t kScan8[64] = {0,  1,  8,  16, 9,  2,  3,  10, 17, 24, 32, 25, 18, 11, 4,  5,
                            12, 19, 26, 33, 40, 48, 41, 34, 27, 20, 13, 6,  7,  14, 21, 28,
                            35, 42, 49, 56, 57, 50, 43, 36, 29, 22, 15, 23, 30, 37, 44, 51,
                            58, 59, 52, 45, 38, 31, 39, 46, 53, 60, 61, 54, 47, 55, 62, 63};
const int8_t kTransform8[8][8] = {
    {64, 64, 64, 64, 64, 64, 64, 64},         {89, 75, 50, 18, -18, -50, -75, -89},
    {83, 36, -36, -83, -83, -36, 36, 83},     {75, -18, -89, -50, 50, 89, 18, -75},
    {64, -64, -64, 64, 64, -64, -64, 64},     {50, -89, 18, 75, -75, -18, 89, -50},
    {36, -83, 83, -36, -36, 83, -83, 36},     {18, -50, 75, -89, 89, -75, 50, -18}};
const int8_t kLumaFilter[4][8] = {{0, 0, 0, 64, 0, 0, 0, 0},
                                  {-1, 4, -10, 58, 17, -5, 1, 0},
                                  {-1, 4, -11, 40, 40, -11, 4, -1},
                                  {0, 1, -5, 17, 58, -10, 4, -1}};
const int8_t kChromaFilter[8][4] = {{0, 64, 0, 0},     {-2, 58, 10, -2}, {-4, 54, 16, -2},
                                    {-6, 46, 28, -4},  {-4, 36, 36, -4}, {-4, 28, 46, -6},
                                    {-2, 16, 54, -4},  {-2, 10, 58, -2}};

namespace {
const int kQuantScale[6] = {26214, 23302, 20560, 18396, 16384, 14564};
const int kLevelScale[6] = {40, 45, 51, 57, 64, 72};
const uint8_t kChromaQp[14] = {29, 30, 31, 32, 33, 33, 34, 34, 35, 35, 36, 36, 37, 37};

inline int basis(int n, int k, int i) { return n == 8 ? kTransform8[k][i] : kTransform8[2 * k][i]; }
inline int16_t sat16(int64_t v) { return static_cast<int16_t>(v < -32768 ? -32768 : (v > 32767 ? 32767 : v)); }
}  // namespace

int chroma_qp(int qp) {
  qp = clip3(0, kMaxQp, qp);
  if (qp < 30) return qp;
  if (qp < 44) return kChromaQp[qp - 30];
  return qp - 6;
}

void inverse_transform(const int16_t* coef, int16_t* res, int n) {
  int16_t mid[64];
  for (int j = 0; j < n; ++j)
    for (int i = 0; i < n; ++i) {
      int64_t s = 0;
      for (int k = 0; k < n; ++k) s += static_cast<int64_t>(basis(n, k, i)) * coef[k * n + j];
      mid[i * n + j] = sat16((s + 64) >> 7);
    }
  for (int i = 0; i < n; ++i)
    for (int j = 0; j < n; ++j) {
      int64_t s = 0;
      for (int k = 0; k < n; ++k) s += static_cast<int64_t>(basis(n, k, j)) * mid[i * n + k];
      res[i * n + j] = sat16((s + 2048) >> 12);
    }
}

void forward_transform(const int16_t* res, int16_t* coef, int n) {
  const int lg = n == 8 ? 3 : 2;
  const int s1 = lg - 1, s2 = lg + 6;
  int32_t tmp[64];
  for (int k = 0; k < n; ++k)
    for (int j = 0; j < n; ++j) {
      int32_t s = 0;
      for (int i = 0; i < n; ++i) s += basis(n, k, i) * res[i * n + j];
      tmp[k * n + j] = (s + (1 << (s1 - 1))) >> s1;
    }
  for (int k = 0; k < n; ++k)
    for (int l = 0; l < n; ++l) {
      int64_t s = 0;
      for (int j = 0; j < n; ++j) s += static_cast<int64_t>(basis(n, l, j)) * tmp[k * n + j];
      coef[k * n + l] = sat16((s + (1 << (s2 - 1))) >> s2);
    }
}

void dequantize(const int16_t* levels, int16_t* coef, int n, int qp) {
  qp = clip3(0, kMaxQp, qp);
  const int bd = (n == 8 ? 3 : 2) + 3;
  const int64_t scale = static_cast<int64_t>(16 * kLevelScale[qp % 6]) << (qp / 6);
  for (int i = 0; i < n * n; ++i) coef[i] = sat16((levels[i] * scale + (1 << (bd - 1))) >> bd);
}

int quantize(const int16_t* coef, int16_t* levels, int n, int qp, int deadzone) {
  qp = clip3(0, kMaxQp, qp);
  const int qbits = 14 + qp / 6 + (n == 8 ? 4 : 5);
  const int64_t offset = static_cast<int64_t>(deadzone) << (qbits - 9);
  int nz = 0;
  for (int i = 0; i < n * n; ++i) {
    const int64_t a = coef[i] < 0 ? -coef[i] : coef[i];
    int64_t l = (a * kQuantScale[qp % 6] + offset) >> qbits;
    if (l > 32767) l = 32767;
    levels[i] = static_cast<int16_t>(coef[i] < 0 ? -l : l);
    nz += l != 0;
  }
  return nz;
}

bool IntraAvail::available(int x, int y) const {
  const int mbsize = chroma ? 8 : 16;
  if (x < 0 || y < 0 || x >= mbw * mbsize || y >= mbh * mbsize) return false;
  const int mb = (y / mbsize) * mbw + x / mbsize;
  if (mb != cur_mb) return mb < cur_mb;
  if (chroma) return false;
  const int bx = (x & 15) >> 2, by = (y & 15) >> 2;
  const int z = ((by >> 1) * 2 + (bx >> 1)) * 4 + (by & 1) * 2 + (bx & 1);
  return z < cur_z;
}

namespace {
struct Angular {
  bool vertical;
  int angle;
};
// Modes 2..10. Mode 0 is planar, mode 1 is DC.
const Angular kAngular[9] = {{true, 0},   {false, 0},  {true, -13}, {false, -13}, {true, -32},
                             {true, 13},  {false, 13}, {true, 32},  {false, 32}};
}  // namespace

void predict_intra(const Plane& plane, int x0, int y0, int n, int mode, const IntraAvail& av, uint8_t* out) {
  // Reference samples, ordered from the bottom-left sample up to the top-right sample.
  const int count = 4 * n + 1;
  uint8_t line[65];
  bool ok[65];
  int any = -1;
  for (int i = 0; i < count; ++i) {
    int x, y;
    if (i < 2 * n) {
      x = x0 - 1;
      y = y0 + 2 * n - 1 - i;
    } else if (i == 2 * n) {
      x = x0 - 1;
      y = y0 - 1;
    } else {
      x = x0 + (i - 2 * n - 1);
      y = y0 - 1;
    }
    ok[i] = av.available(x, y);
    line[i] = ok[i] ? plane.at(x, y) : 0;
    if (ok[i] && any < 0) any = i;
  }
  if (any < 0) {
    for (int i = 0; i < count; ++i) line[i] = 128;
  } else {
    for (int i = 0; i < any; ++i) line[i] = line[any];
    for (int i = any + 1; i < count; ++i)
      if (!ok[i]) line[i] = line[i - 1];
  }
  // side[0] is the corner, side[1 + i] = left[i]; main[0] is the corner, main[1 + i] = top[i].
  uint8_t left[33], top[33];
  left[0] = top[0] = line[2 * n];
  for (int i = 0; i < 2 * n; ++i) {
    left[1 + i] = line[2 * n - 1 - i];
    top[1 + i] = line[2 * n + 1 + i];
  }
  const int lg = n == 16 ? 4 : (n == 8 ? 3 : 2);
  if (mode == 0) {
    for (int y = 0; y < n; ++y)
      for (int x = 0; x < n; ++x)
        out[y * n + x] = static_cast<uint8_t>(((n - 1 - x) * left[1 + y] + (x + 1) * top[1 + n] +
                                               (n - 1 - y) * top[1 + x] + (y + 1) * left[1 + n] + n) >>
                                              (lg + 1));
    return;
  }
  if (mode == 1) {
    int s = n;
    for (int i = 0; i < n; ++i) s += left[1 + i] + top[1 + i];
    const uint8_t dc = static_cast<uint8_t>(s >> (lg + 1));
    for (int i = 0; i < n * n; ++i) out[i] = dc;
    return;
  }
  const Angular a = kAngular[clip3(2, kNumIntraModes - 1, mode) - 2];
  const uint8_t* mainref = a.vertical ? top : left;
  const uint8_t* sideref = a.vertical ? left : top;
  int16_t buf[3 * 16 + 2];
  int16_t* ref = buf + n;  // ref[k] valid for k in [-n, 2n]
  for (int k = 0; k <= 2 * n; ++k) ref[k] = mainref[k];
  if (a.angle < 0) {
    const int inv = a.angle == -13 ? -630 : -256;
    for (int k = -1; k >= (n * a.angle) >> 5; --k) ref[k] = sideref[(k * inv + 128) >> 8];
  }
  for (int r = 0; r < n; ++r) {
    const int pos = (r + 1) * a.angle;
    const int idx = pos >> 5, frac = pos & 31;
    for (int c = 0; c < n; ++c) {
      const int i = c + idx + 1;
      const int v = frac ? ((32 - frac) * ref[i] + frac * ref[i + 1] + 16) >> 5 : ref[i];
      if (a.vertical)
        out[r * n + c] = static_cast<uint8_t>(v);
      else
        out[c * n + r] = static_cast<uint8_t>(v);
    }
  }
}

namespace {
template <int Taps>
void mc_generic(const Plane& ref, int x0, int y0, int w, int h, int fx, int fy, const int8_t* cx, const int8_t* cy,
                int32_t* out) {
  constexpr int before = Taps / 2 - 1;
  const int fw = w + Taps - 1, fh = h + Taps - 1;
  uint8_t src[(16 + 7) * (16 + 7)];
  const int sx = x0 - before, sy = y0 - before;
  const bool inside = sx >= 0 && sy >= 0 && sx + fw <= ref.w && sy + fh <= ref.h;
  for (int y = 0; y < fh; ++y)
    for (int x = 0; x < fw; ++x) src[y * fw + x] = inside ? ref.at(sx + x, sy + y) : ref.clamped(sx + x, sy + y);
  if (fx == 0 && fy == 0) {
    for (int y = 0; y < h; ++y)
      for (int x = 0; x < w; ++x) out[y * w + x] = src[(y + before) * fw + x + before] << 6;
    return;
  }
  if (fy == 0) {
    for (int y = 0; y < h; ++y)
      for (int x = 0; x < w; ++x) {
        int s = 0;
        for (int k = 0; k < Taps; ++k) s += cx[k] * src[(y + before) * fw + x + k];
        out[y * w + x] = s;
      }
    return;
  }
  if (fx == 0) {
    for (int y = 0; y < h; ++y)
      for (int x = 0; x < w; ++x) {
        int s = 0;
        for (int k = 0; k < Taps; ++k) s += cy[k] * src[(y + k) * fw + x + before];
        out[y * w + x] = s;
      }
    return;
  }
  int32_t tmp[(16 + 7) * 16];
  for (int y = 0; y < fh; ++y)
    for (int x = 0; x < w; ++x) {
      int s = 0;
      for (int k = 0; k < Taps; ++k) s += cx[k] * src[y * fw + x + k];
      tmp[y * w + x] = s;
    }
  for (int y = 0; y < h; ++y)
    for (int x = 0; x < w; ++x) {
      int s = 0;
      for (int k = 0; k < Taps; ++k) s += cy[k] * tmp[(y + k) * w + x];
      out[y * w + x] = s >> 6;
    }
}
}  // namespace

void mc_luma(const Plane& ref, int x0, int y0, int w, int h, Mv mv, int32_t* out) {
  const int fx = mv.x & 3, fy = mv.y & 3;
  mc_generic<8>(ref, x0 + (mv.x >> 2), y0 + (mv.y >> 2), w, h, fx, fy, kLumaFilter[fx], kLumaFilter[fy], out);
}

void mc_chroma(const Plane& ref, int x0, int y0, int w, int h, Mv mv, int32_t* out) {
  const int fx = mv.x & 7, fy = mv.y & 7;
  mc_generic<4>(ref, x0 + (mv.x >> 3), y0 + (mv.y >> 3), w, h, fx, fy, kChromaFilter[fx], kChromaFilter[fy], out);
}

void finish_uni(const int32_t* a, int count, uint8_t* out) {
  for (int i = 0; i < count; ++i) out[i] = clip8((a[i] + 32) >> 6);
}

void finish_bi(const int32_t* a, const int32_t* b, int count, uint8_t* out) {
  for (int i = 0; i < count; ++i) out[i] = clip8((a[i] + b[i] + 64) >> 7);
}

namespace {
int beta_of(int q) { return q < 16 ? 0 : (q <= 28 ? q - 10 : 2 * q - 38); }
int tc_of(int q) {
  q = clip3(0, 53, q);
  if (q < 18) return 0;
  const int t = ((q - 16) * (q - 16) + 32) >> 6;
  return t < 1 ? 1 : t;
}

struct EdgeCtx {
  const MbInfo* mbs;
  int mbw;
  const MbInfo& mb_at4(int x4, int y4) const { return mbs[(y4 >> 2) * mbw + (x4 >> 2)]; }
  int strength(int px, int py, int qx, int qy) const {
    const MbInfo& p = mb_at4(px, py);
    const MbInfo& q = mb_at4(qx, qy);
    if (p.intra || q.intra) return 2;
    if ((p.nz4 >> ((py & 3) * 4 + (px & 3))) & 1) return 1;
    if ((q.nz4 >> ((qy & 3) * 4 + (qx & 3))) & 1) return 1;
    const int bp = ((py >> 1) & 1) * 2 + ((px >> 1) & 1), bq = ((qy >> 1) & 1) * 2 + ((qx >> 1) & 1);
    if (p.use[bp] != q.use[bq]) return 1;
    for (int l = 0; l < 2; ++l)
      if ((p.use[bp] >> l) & 1) {
        if (iabs(p.mv[bp][l].x - q.mv[bq][l].x) >= 4 || iabs(p.mv[bp][l].y - q.mv[bq][l].y) >= 4) return 1;
      }
    return 0;
  }
  // Is the edge on the left (vertical) or top (horizontal) of 4x4 block (x4, y4) a coded edge?
  bool coded_edge(int x4, int y4, bool vertical) const {
    const int c = vertical ? (x4 & 3) : (y4 & 3);
    if (c == 0 || c == 2) return true;
    return !mb_at4(x4, y4).t8;
  }
};

// Filters `lines` sample lines across one edge. s points at q0 of the first line; step crosses the
// edge, along moves to the next line.
void filter_luma(uint8_t* s, int step, int along, int bs, int qp) {
  const int beta = beta_of(qp), tc = tc_of(qp + (bs == 2 ? 2 : 0));
  if (tc == 0) return;
  auto P = [&](int line, int i) -> int { return s[line * along - (i + 1) * step]; };
  auto Q = [&](int line, int i) -> int { return s[line * along + i * step]; };
  const int dp0 = iabs(P(0, 2) - 2 * P(0, 1) + P(0, 0)), dp3 = iabs(P(3, 2) - 2 * P(3, 1) + P(3, 0));
  const int dq0 = iabs(Q(0, 2) - 2 * Q(0, 1) + Q(0, 0)), dq3 = iabs(Q(3, 2) - 2 * Q(3, 1) + Q(3, 0));
  if (dp0 + dq0 + dp3 + dq3 >= beta) return;
  const int side = (beta + (beta >> 1)) >> 3;
  const bool fp = dp0 + dp3 < side, fq = dq0 + dq3 < side;
  for (int line = 0; line < 4; ++line) {
    uint8_t* q0 = s + line * along;
    const int p0 = q0[-step], p1 = q0[-2 * step], p2 = q0[-3 * step];
    const int v0 = q0[0], v1 = q0[step], v2 = q0[2 * step];
    int delta = (9 * (v0 - p0) - 3 * (v1 - p1) + 8) >> 4;
    if (iabs(delta) >= tc * 10) continue;
    delta = clip3(-tc, tc, delta);
    q0[-step] = clip8(p0 + delta);
    q0[0] = clip8(v0 - delta);
    if (fp) q0[-2 * step] = clip8(p1 + clip3(-(tc >> 1), tc >> 1, (((p2 + p0 + 1) >> 1) - p1 + delta) >> 1));
    if (fq) q0[step] = clip8(v1 + clip3(-(tc >> 1), tc >> 1, (((v2 + v0 + 1) >> 1) - v1 - delta) >> 1));
  }
}

void filter_chroma(uint8_t* s, int step, int qp) {
  const int tc = tc_of(chroma_qp(qp) + 2);
  if (tc == 0) return;
  const int p0 = s[-step], p1 = s[-2 * step], q0 = s[0], q1 = s[step];
  const int delta = clip3(-tc, tc, ((((q0 - p0) * 4) + p1 - q1 + 4) >> 3));
  s[-step] = clip8(p0 + delta);
  s[0] = clip8(q0 - delta);
}
}  // namespace

void deblock_picture(Picture& pic, const MbInfo* mbs, int mbw, int mbh) {
  const EdgeCtx e{mbs, mbw};
  Plane& Y = pic.p[0];
  const int w4 = mbw * 4, h4 = mbh * 4;
  for (int dir = 0; dir < 2; ++dir) {
    const bool vertical = dir == 0;
    // Luma edges in raster order of 4x4 blocks.
    for (int y4 = 0; y4 < h4; ++y4)
      for (int x4 = 0; x4 < w4; ++x4) {
        if (vertical ? x4 == 0 : y4 == 0) continue;
        if (!e.coded_edge(x4, y4, vertical)) continue;
        const int px = vertical ? x4 - 1 : x4, py = vertical ? y4 : y4 - 1;
        const int bs = e.strength(px, py, x4, y4);
        if (bs == 0) continue;
        const int qp = (e.mb_at4(px, py).qp + e.mb_at4(x4, y4).qp + 1) >> 1;
        uint8_t* s = Y.row(y4 * 4) + x4 * 4;
        if (vertical)
          filter_luma(s, 1, Y.w, bs, qp);
        else
          filter_luma(s, Y.w, 1, bs, qp);
      }
    // Chroma edges on macroblock boundaries where the luma strength is 2, one line at a time.
    for (int c = 1; c < 3; ++c) {
      Plane& C = pic.p[c];
      for (int cy = 0; cy < C.h; ++cy)
        for (int cx = 0; cx < C.w; ++cx) {
          const int edge = vertical ? cx : cy;
          if (edge == 0 || (edge & 7) != 0) continue;
          // Luma 4x4 block on the q side covering this chroma line.
          const int qx4 = cx >> 1, qy4 = cy >> 1;
          const int px4 = vertical ? qx4 - 1 : qx4, py4 = vertical ? qy4 : qy4 - 1;
          if (e.strength(px4, py4, qx4, qy4) != 2) continue;
          const int qp = (e.mb_at4(px4, py4).qp + e.mb_at4(qx4, qy4).qp + 1) >> 1;
          filter_chroma(C.row(cy) + cx, vertical ? 1 : C.w, qp);
        }
    }
  }
}

int satd_block(const uint8_t* a, int astride, const uint8_t* b, int bstride, int w, int h) {
  int total = 0;
  for (int by = 0; by < h; by += 4)
    for (int bx = 0; bx < w; bx += 4) {
      int d[16], t[16];
      for (int y = 0; y < 4; ++y)
        for (int x = 0; x < 4; ++x) d[y * 4 + x] = a[(by + y) * astride + bx + x] - b[(by + y) * bstride + bx + x];
      for (int y = 0; y < 4; ++y) {
        const int s0 = d[y * 4] + d[y * 4 + 3], s1 = d[y * 4 + 1] + d[y * 4 + 2];
        const int d0 = d[y * 4] - d[y * 4 + 3], d1 = d[y * 4 + 1] - d[y * 4 + 2];
        t[y * 4] = s0 + s1;
        t[y * 4 + 1] = s0 - s1;
        t[y * 4 + 2] = d0 + d1;
        t[y * 4 + 3] = d0 - d1;
      }
      for (int x = 0; x < 4; ++x) {
        const int s0 = t[x] + t[12 + x], s1 = t[4 + x] + t[8 + x];
        const int d0 = t[x] - t[12 + x], d1 = t[4 + x] - t[8 + x];
        total += iabs(s0 + s1) + iabs(s0 - s1) + iabs(d0 + d1) + iabs(d0 - d1);
      }
    }
  return total >> 1;
}

int sad_block(const uint8_t* a, int astride, const uint8_t* b, int bstride, int w, int h) {
  int s = 0;
  for (int y = 0; y < h; ++y)
    for (int x = 0; x < w; ++x) s += iabs(a[y * astride + x] - b[y * bstride + x]);
  return s;
}

}  // namespace ks
