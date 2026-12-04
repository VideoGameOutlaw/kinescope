// Encoder side of the macroblock syntax. Templated on the sink so the same code both codes
// bins (RangeEncoder) and estimates their cost for rate-distortion decisions (CostCounter).
#pragma once
#include <cstdint>

#include "common.hpp"
#include "dsp.hpp"
#include "syntax.hpp"

namespace ks {

// A complete macroblock decision with its quantised levels and reconstruction.
struct MbDecision {
  bool skip = false;
  bool intra = false;
  uint8_t kind = kMbSkip;
  int8_t bmode[16] = {};  // intra luma modes in coding order
  int cmode = 0;
  uint8_t dir[4] = {};    // per partition: 1 list 0, 2 list 1, 3 both
  Mv mv[4][2];            // per partition
  bool t8 = true;
  uint8_t cbp = 0;
  int qp = 0;             // quantiser of the levels
  int16_t luma4[16][16];
  int16_t luma8[4][64];
  int16_t chroma[2][4][16];
  uint16_t has4 = 0;
  uint8_t hasc[2] = {0, 0};
  uint8_t recy[256];
  uint8_t recc[2][64];
  int64_t ssd = 0;
  uint64_t bits_q8 = 0;
};

inline int mb_quad_sub(int q, int s) { return ((q >> 1) * 2 + (s >> 1)) * 4 + (q & 1) * 2 + (s & 1); }

inline void intra_block_pos(int kind, int k, int& x4, int& y4) {
  if (kind == kMbIntra16) {
    x4 = y4 = 0;
  } else if (kind == kMbIntra8) {
    x4 = (k & 1) * 2;
    y4 = (k >> 1) * 2;
  } else {
    x4 = (k & 1) + ((k >> 2) & 1) * 2;
    y4 = ((k >> 1) & 1) + ((k >> 3) & 1) * 2;
  }
}

template <class S>
void put_eg(S& s, int v, int k) {
  while (v >= (1 << k)) {
    s.bypass(1);
    v -= 1 << k;
    ++k;
  }
  s.bypass(0);
  while (k-- > 0) s.bypass((v >> k) & 1);
}

template <class S>
void put_mvd(S& s, Contexts& c, int comp, int v) {
  s.encode(v != 0, c.mvd[comp][0]);
  if (v == 0) return;
  const int mag = iabs(v);
  int k = 0;
  while (k < 8) {
    const int more = mag - 1 > k;
    s.encode(more, c.mvd[comp][1 + (k < 3 ? k : 3)]);
    if (!more) break;
    ++k;
  }
  if (k == 8) put_eg(s, mag - 9, 3);
  s.bypass(v < 0);
}

template <class S>
void put_block(S& s, Contexts& c, int cat, const int16_t* levels) {
  const int n = cat == kCatLuma8 ? 64 : 16;
  const uint8_t* scan = n == 64 ? kScan8 : kScan4;
  int last = -1;
  for (int i = 0; i < n; ++i)
    if (levels[scan[i]]) last = i;
  for (int i = 0; i < n - 1; ++i) {
    const int ci = sig_ctx(cat, i);
    const int sig = levels[scan[i]] != 0;
    s.encode(sig, c.sig[cat][ci]);
    if (!sig) continue;
    s.encode(i == last, c.last[cat][ci]);
    if (i == last) break;
  }
  int gt1 = 0, eq1 = 0;
  for (int i = last; i >= 0; --i) {
    const int v = levels[scan[i]];
    if (!v) continue;
    const int mag = iabs(v);
    const int ci = gt1 ? 0 : (1 + eq1 < 4 ? 1 + eq1 : 4);
    s.encode(mag > 1, c.gt1[cat][ci]);
    if (mag == 1) {
      ++eq1;
    } else {
      const int rest = mag - 2;
      const int lc = gt1 < 4 ? gt1 : 4;
      for (int b = 0; b < 14; ++b) {
        const int more = rest > b;
        s.encode(more, c.lvl[cat][lc]);
        if (!more) break;
      }
      if (rest >= 14) put_eg(s, rest - 14, 0);
      ++gt1;
    }
    s.bypass(v < 0);
  }
}

// Writes one macroblock and updates the motion and mode fields of grid.at(mbx, mby) the same
// way the decoder does. qp_pred is the running quantiser; returns the quantiser after the MB.
template <class S>
int write_mb(S& s, Contexts& c, const MbGrid& g, int mbx, int mby, FrameType ft, const MbDecision& d, int qp_pred) {
  MbInfo& m = g.at(mbx, mby);
  for (int8_t& v : m.imode) v = -1;
  for (int b = 0; b < 4; ++b) {
    m.use[b] = 0;
    m.mv[b][0] = m.mv[b][1] = Mv{};
  }
  m.skip = d.skip;
  m.cbp = 0;
  const int slot = ft == kFrameB ? 1 : 0;
  if (ft != kFrameI) s.encode(d.skip, c.skip[slot][g.skip_ctx(mbx, mby)]);
  if (d.skip) {
    const PartRect r = part_rect(kMbInter16, 0);
    const int dir = ft == kFrameB ? 3 : 1;
    for (int l = 0; l < 2; ++l)
      if ((dir >> l) & 1) {
        const Mv p = g.predict_mv(mbx, mby, r, l);
        for (int b = 0; b < 4; ++b) m.mv[b][l] = p;
      }
    for (int b = 0; b < 4; ++b) m.use[b] = static_cast<uint8_t>(dir);
    return qp_pred;
  }
  if (ft != kFrameI) s.encode(d.intra, c.intra[slot]);
  if (d.intra) {
    s.encode(d.kind != kMbIntra16, c.itype[0]);
    if (d.kind != kMbIntra16) s.encode(d.kind == kMbIntra4, c.itype[1]);
    const int nb = d.kind == kMbIntra16 ? 1 : (d.kind == kMbIntra8 ? 4 : 16);
    const int span = d.kind == kMbIntra16 ? 4 : (d.kind == kMbIntra8 ? 2 : 1);
    for (int k = 0; k < nb; ++k) {
      int x4, y4;
      intra_block_pos(d.kind, k, x4, y4);
      const int mpm = g.most_probable_mode(mbx, mby, x4, y4);
      const int mode = d.bmode[k];
      s.encode(mode == mpm, c.mpm);
      if (mode != mpm) {
        const int rem = mode < mpm ? mode : mode - 1;
        for (int b = 3; b >= 0; --b) s.bypass((rem >> b) & 1);
      }
      for (int y = 0; y < span; ++y)
        for (int x = 0; x < span; ++x) m.imode[(y4 + y) * 4 + x4 + x] = static_cast<int8_t>(mode);
    }
    s.encode(d.cmode >> 1, c.cmode[0]);
    s.encode(d.cmode & 1, c.cmode[1]);
  } else {
    if (ft == kFrameP) {
      s.encode(d.kind != kMbInter16, c.ppart[0]);
      if (d.kind != kMbInter16) {
        s.encode(d.kind != kMbInter16x8, c.ppart[1]);
        if (d.kind != kMbInter16x8) s.encode(d.kind == kMbInter8x8, c.ppart[2]);
      }
    } else {
      s.encode(d.kind != kMbInter16, c.bpart[0]);
      if (d.kind != kMbInter16) s.encode(d.kind == kMbInter8x16, c.bpart[1]);
    }
    for (int p = 0; p < part_count(d.kind); ++p) {
      const int dir = d.dir[p];
      if (ft == kFrameB) {
        s.encode(dir != 3, c.bdir[0]);
        if (dir != 3) s.encode(dir == 2, c.bdir[1]);
      }
      const PartRect r = part_rect(d.kind, p);
      for (int l = 0; l < 2; ++l) {
        if (!((dir >> l) & 1)) continue;
        const Mv pred = g.predict_mv(mbx, mby, r, l);
        put_mvd(s, c, 0, d.mv[p][l].x - pred.x);
        put_mvd(s, c, 1, d.mv[p][l].y - pred.y);
        for (int y = 0; y < r.h; ++y)
          for (int x = 0; x < r.w; ++x) m.mv[(r.y + y) * 2 + r.x + x][l] = d.mv[p][l];
      }
      for (int y = 0; y < r.h; ++y)
        for (int x = 0; x < r.w; ++x) m.use[(r.y + y) * 2 + r.x + x] = static_cast<uint8_t>(dir);
    }
    s.encode(d.t8, c.t8);
  }
  uint8_t cbp = 0;
  for (int q = 0; q < 4; ++q) {
    const int bit = (d.cbp >> q) & 1;
    s.encode(bit, c.cbp[g.cbp_ctx(mbx, mby, q, cbp)]);
    cbp |= static_cast<uint8_t>(bit << q);
  }
  s.encode((d.cbp >> 4) & 1, c.cbpc[0]);
  s.encode((d.cbp >> 5) & 1, c.cbpc[1]);
  m.cbp = d.cbp;
  int qp = qp_pred;
  if (d.cbp) {
    const int dq = d.qp - qp_pred;
    s.encode(dq != 0, c.dqp[0]);
    if (dq != 0) {
      s.bypass(dq < 0);
      const int mag = iabs(dq);
      for (int k = 1; k < 26; ++k) {
        const int more = mag > k;
        s.encode(more, c.dqp[1]);
        if (!more) break;
      }
    }
    qp = d.qp;
  }
  for (int q = 0; q < 4; ++q) {
    if (!((d.cbp >> q) & 1)) continue;
    if (d.t8) {
      put_block(s, c, kCatLuma8, d.luma8[q]);
    } else {
      for (int sb = 0; sb < 4; ++sb) {
        const int b = mb_quad_sub(q, sb);
        const int has = (d.has4 >> b) & 1;
        s.encode(has, c.cbf[0]);
        if (has) put_block(s, c, kCatLuma4, d.luma4[b]);
      }
    }
  }
  for (int pl = 0; pl < 2; ++pl) {
    if (!((d.cbp >> (4 + pl)) & 1)) continue;
    for (int b = 0; b < 4; ++b) {
      const int has = (d.hasc[pl] >> b) & 1;
      s.encode(has, c.cbf[1]);
      if (has) put_block(s, c, kCatChroma, d.chroma[pl][b]);
    }
  }
  return qp;
}

}  // namespace ks
