#include "frame_encoder.hpp"

#include <cstdint>
#include <cstring>
#include <limits>
#include <vector>

#include "dsp.hpp"
#include "rangecoder.hpp"
#include "writer.hpp"

namespace ks {

int64_t lambda_ssd_q8(int qp) {
  // 0.85 * 2^((qp - 12) / 3), in 1/256.
  static const int base[3] = {256, 323, 406};
  const int t = clip3(0, kMaxQp, qp) + 24;
  const int e = t / 3 - 12;
  int64_t v = base[t % 3];
  v = e >= 0 ? v << e : v >> -e;
  return (v * 218) >> 8;
}

int lambda_sad_q8(int qp) {
  const uint64_t x = static_cast<uint64_t>(lambda_ssd_q8(qp)) * 256u;
  uint64_t r = 0;
  while ((r + 1) * (r + 1) <= x) ++r;  // small values: a linear search is fine
  return static_cast<int>(r);
}

namespace {

constexpr int kDeadzoneIntra = 171;
constexpr int kDeadzoneInter = 85;
constexpr int64_t kInf = std::numeric_limits<int64_t>::max() / 4;

int mvd_bits(int v) {
  if (v == 0) return 1;
  int a = iabs(v), lg = 0;
  while (a > 1) {
    a >>= 1;
    ++lg;
  }
  return 2 * lg + 3;
}

int64_t ssd(const uint8_t* a, int as, const uint8_t* b, int bs, int w, int h) {
  int64_t s = 0;
  for (int y = 0; y < h; ++y)
    for (int x = 0; x < w; ++x) {
      const int d = a[y * as + x] - b[y * bs + x];
      s += d * d;
    }
  return s;
}

// Transforms, quantises and reconstructs one n x n residual block. Returns the non-zero count.
int code_block(const uint8_t* src, int ss, const uint8_t* pred, int ps, int n, int qp, int dz, int16_t* levels,
               uint8_t* rec, int rs) {
  int16_t res[64], coef[64];
  for (int y = 0; y < n; ++y)
    for (int x = 0; x < n; ++x) res[y * n + x] = static_cast<int16_t>(src[y * ss + x] - pred[y * ps + x]);
  forward_transform(res, coef, n);
  const int nz = quantize(coef, levels, n, qp, dz);
  if (nz) {
    dequantize(levels, coef, n, qp);
    inverse_transform(coef, res, n);
  }
  for (int y = 0; y < n; ++y)
    for (int x = 0; x < n; ++x) rec[y * rs + x] = clip8(pred[y * ps + x] + (nz ? res[y * n + x] : 0));
  return nz;
}

class FrameEncoder {
 public:
  FrameEncoder(const FrameEncodeParams& p, FrameEncodeResult& out) : p_(p), out_(out) {
    mbw_ = p.src->width() / 16;
    mbh_ = p.src->height() / 16;
    out_.recon.alloc(p.src->width(), p.src->height());
    out_.mbs.assign(static_cast<size_t>(mbw_) * static_cast<size_t>(mbh_), MbInfo{});
    grid_ = MbGrid{out_.mbs.data(), mbw_, mbh_};
  }

  void run() {
    std::vector<int> aq(static_cast<size_t>(mbw_ * mbh_), 0);
    if (p_.aq) compute_aq(aq);
    int qp_pred = p_.qp;
    for (int mby = 0; mby < mbh_; ++mby)
      for (int mbx = 0; mbx < mbw_; ++mbx) {
        const int qp = clip3(0, kMaxQp, p_.qp + aq[static_cast<size_t>(mby * mbw_ + mbx)]);
        qp_pred = macroblock(mbx, mby, qp, qp_pred);
      }
    enc_.finish();
    FrameHeader fh;
    fh.type = p_.type;
    fh.poc = p_.poc;
    fh.qp = p_.qp;
    fh.deblock = p_.deblock;
    out_.packet.clear();
    write_frame_header(fh, out_.packet);
    out_.packet.insert(out_.packet.end(), enc_.out().begin(), enc_.out().end());
    if (p_.deblock) deblock_picture(out_.recon, out_.mbs.data(), mbw_, mbh_);
  }

 private:
  void compute_aq(std::vector<int>& aq) const {
    std::vector<int64_t> lg(aq.size());
    int64_t sum = 0;
    for (int mby = 0; mby < mbh_; ++mby)
      for (int mbx = 0; mbx < mbw_; ++mbx) {
        int64_t s = 0, s2 = 0;
        for (int y = 0; y < 16; ++y)
          for (int x = 0; x < 16; ++x) {
            const int v = p_.src->p[0].at(mbx * 16 + x, mby * 16 + y);
            s += v;
            s2 += v * v;
          }
        const uint64_t var = static_cast<uint64_t>(s2 - (s * s) / 256) + 256;
        const int64_t l = static_cast<int64_t>(log2_q16(static_cast<uint32_t>(var > 0x7FFFFFFF ? 0x7FFFFFFF : var)));
        lg[static_cast<size_t>(mby * mbw_ + mbx)] = l;
        sum += l;
      }
    const int64_t avg = sum / static_cast<int64_t>(aq.size());
    for (size_t i = 0; i < aq.size(); ++i) {
      const int64_t d = lg[i] - avg;  // Q16 log2 ratio
      aq[i] = clip3(-4, 4, static_cast<int>((d >= 0 ? d + 32768 : d - 32768) / 65536));
    }
  }

  void load_source(int mbx, int mby) {
    for (int y = 0; y < 16; ++y) std::memcpy(srcy_ + y * 16, p_.src->p[0].row(mby * 16 + y) + mbx * 16, 16);
    for (int c = 0; c < 2; ++c)
      for (int y = 0; y < 8; ++y) std::memcpy(srcc_[c] + y * 8, p_.src->p[1 + c].row(mby * 8 + y) + mbx * 8, 8);
  }

  void reset_mb_info(int mbx, int mby) {
    MbInfo& m = grid_.at(mbx, mby);
    m = MbInfo{};
    for (int8_t& v : m.imode) v = -1;
  }

  // Full rate-distortion cost of a decision: distortion is already in d.ssd.
  int64_t rd_cost(MbDecision& d, int mbx, int mby, int qp_pred) {
    Contexts c = ctx_;
    CostCounter cc;
    write_mb(cc, c, grid_, mbx, mby, p_.type, d, qp_pred);
    d.bits_q8 = cc.bits_q8();
    return d.ssd * 256 + ((lambda_ * static_cast<int64_t>(d.bits_q8)) >> 8);
  }

  void consider(MbDecision& d, int mbx, int mby, int qp_pred) {
    const int64_t j = rd_cost(d, mbx, mby, qp_pred);
    if (j < best_cost_) {
      best_cost_ = j;
      best_ = d;
    }
  }

  // Luma and chroma residual of an inter prediction.
  void code_inter_residual(MbDecision& d, const uint8_t* predy, const uint8_t predc[2][64], int qp) {
    d.cbp = 0;
    d.has4 = 0;
    d.qp = qp;
    d.ssd = 0;
    for (int q = 0; q < 4; ++q) {
      const int ox = (q & 1) * 8, oy = (q >> 1) * 8;
      if (d.t8) {
        if (code_block(srcy_ + oy * 16 + ox, 16, predy + oy * 16 + ox, 16, 8, qp, kDeadzoneInter, d.luma8[q],
                       d.recy + oy * 16 + ox, 16))
          d.cbp |= static_cast<uint8_t>(1 << q);
      } else {
        for (int s = 0; s < 4; ++s) {
          const int b = mb_quad_sub(q, s), bx = (b & 3) * 4, by = (b >> 2) * 4;
          if (code_block(srcy_ + by * 16 + bx, 16, predy + by * 16 + bx, 16, 4, qp, kDeadzoneInter, d.luma4[b],
                         d.recy + by * 16 + bx, 16)) {
            d.has4 |= static_cast<uint16_t>(1 << b);
            d.cbp |= static_cast<uint8_t>(1 << q);
          }
        }
      }
    }
    d.ssd = ssd(srcy_, 16, d.recy, 16, 16, 16);
    code_chroma(d, predc, qp, kDeadzoneInter);
  }

  void code_chroma(MbDecision& d, const uint8_t predc[2][64], int qp, int dz) {
    const int qpc = chroma_qp(qp);
    for (int c = 0; c < 2; ++c) {
      d.hasc[c] = 0;
      for (int b = 0; b < 4; ++b) {
        const int ox = (b & 1) * 4, oy = (b >> 1) * 4;
        if (code_block(srcc_[c] + oy * 8 + ox, 8, predc[c] + oy * 8 + ox, 8, 4, qpc, dz, d.chroma[c][b],
                       d.recc[c] + oy * 8 + ox, 8))
          d.hasc[c] |= static_cast<uint8_t>(1 << b);
      }
      if (d.hasc[c]) d.cbp |= static_cast<uint8_t>(1 << (4 + c));
      d.ssd += ssd(srcc_[c], 8, d.recc[c], 8, 8, 8);
    }
  }

  // ---- motion estimation ----
  struct Search {
    const Plane* ref;
    const uint8_t* src;  // top-left of the partition, stride 16
    int x0, y0, w, h;
    Mv mvp;
  };

  int mv_cost(Mv mv, Mv mvp) const {
    return (lambda_sad_ * (mvd_bits(mv.x - mvp.x) + mvd_bits(mv.y - mvp.y))) >> 8;
  }

  int sad_int(const Search& s, int ix, int iy) const {
    uint8_t buf[256];
    const int x = s.x0 + ix, y = s.y0 + iy;
    const Plane& r = *s.ref;
    if (x >= 0 && y >= 0 && x + s.w <= r.w && y + s.h <= r.h)
      return sad_block(s.src, 16, r.row(y) + x, r.w, s.w, s.h);
    for (int yy = 0; yy < s.h; ++yy)
      for (int xx = 0; xx < s.w; ++xx) buf[yy * 16 + xx] = r.clamped(x + xx, y + yy);
    return sad_block(s.src, 16, buf, 16, s.w, s.h);
  }

  void predict_part(const Plane& ref, int x0, int y0, int w, int h, Mv mv, uint8_t* out) const {
    int32_t tmp[256];
    mc_luma(ref, x0, y0, w, h, mv, tmp);
    finish_uni(tmp, w * h, out);
  }

  int satd_sub(const Search& s, Mv mv) const {
    uint8_t pred[256];
    predict_part(*s.ref, s.x0, s.y0, s.w, s.h, mv, pred);
    return satd_block(s.src, 16, pred, s.w, s.w, s.h);
  }

  // Hexagon then square integer search, then half- and quarter-pel refinement. Returns the cost.
  int motion_search(const Search& s, const Mv* cands, int ncands, Mv& best) const {
    const int range = 64;
    const int cx = (s.mvp.x + 2) >> 2, cy = (s.mvp.y + 2) >> 2;
    auto cost_int = [&](int ix, int iy) {
      if (iabs(ix - cx) > range || iabs(iy - cy) > range) return std::numeric_limits<int>::max();
      Mv m;
      m.x = static_cast<int16_t>(ix * 4);
      m.y = static_cast<int16_t>(iy * 4);
      return sad_int(s, ix, iy) + mv_cost(m, s.mvp);
    };
    int bx = cx, by = cy, bc = cost_int(cx, cy);
    for (int i = 0; i < ncands; ++i) {
      const int ix = (cands[i].x + 2) >> 2, iy = (cands[i].y + 2) >> 2;
      const int c = cost_int(ix, iy);
      if (c < bc) {
        bc = c;
        bx = ix;
        by = iy;
      }
    }
    static const int hex[6][2] = {{-2, 0}, {2, 0}, {-1, -2}, {1, -2}, {-1, 2}, {1, 2}};
    for (int it = 0; it < 32; ++it) {
      int nx = bx, ny = by;
      for (const auto& h : hex) {
        const int c = cost_int(bx + h[0], by + h[1]);
        if (c < bc) {
          bc = c;
          nx = bx + h[0];
          ny = by + h[1];
        }
      }
      if (nx == bx && ny == by) break;
      bx = nx;
      by = ny;
    }
    for (int step = 0; step < 2; ++step) {
      int nx = bx, ny = by;
      for (int dy = -1; dy <= 1; ++dy)
        for (int dx = -1; dx <= 1; ++dx) {
          if (!dx && !dy) continue;
          const int c = cost_int(bx + dx, by + dy);
          if (c < bc) {
            bc = c;
            nx = bx + dx;
            ny = by + dy;
          }
        }
      if (nx == bx && ny == by) break;
      bx = nx;
      by = ny;
    }
    Mv m = clamp_mv(bx * 4, by * 4);
    int mc = satd_sub(s, m) + mv_cost(m, s.mvp);
    for (int step = 2; step >= 1; step >>= 1) {
      Mv center = m;
      for (int dy = -step; dy <= step; dy += step)
        for (int dx = -step; dx <= step; dx += step) {
          if (!dx && !dy) continue;
          const Mv t = clamp_mv(center.x + dx, center.y + dy);
          const int c = satd_sub(s, t) + mv_cost(t, s.mvp);
          if (c < mc) {
            mc = c;
            m = t;
          }
        }
    }
    best = m;
    return mc;
  }

  void build_inter_pred(const MbDecision& d, int mbx, int mby, uint8_t* py, uint8_t pc[2][64]) const {
    int32_t a[256], b[256];
    uint8_t tmp[256];
    const Picture* refs[2] = {p_.type == kFrameB ? p_.ref0 : p_.ref1, p_.ref1};
    for (int p = 0; p < part_count(d.kind); ++p) {
      const PartRect r = part_rect(d.kind, p);
      const int w = r.w * 8, h = r.h * 8, x0 = mbx * 16 + r.x * 8, y0 = mby * 16 + r.y * 8;
      for (int plane = 0; plane < 3; ++plane) {
        const int sh = plane ? 1 : 0, pw = w >> sh, ph = h >> sh;
        int32_t* outs[2] = {a, b};
        int used = 0;
        for (int l = 0; l < 2; ++l) {
          if (!((d.dir[p] >> l) & 1)) continue;
          if (plane == 0)
            mc_luma(refs[l]->p[0], x0, y0, pw, ph, d.mv[p][l], outs[used]);
          else
            mc_chroma(refs[l]->p[plane], x0 >> 1, y0 >> 1, pw, ph, d.mv[p][l], outs[used]);
          ++used;
        }
        if (used == 2)
          finish_bi(a, b, pw * ph, tmp);
        else
          finish_uni(a, pw * ph, tmp);
        uint8_t* dst = plane == 0 ? py : pc[plane - 1];
        const int stride = plane == 0 ? 16 : 8, ox = (r.x * 8) >> sh, oy = (r.y * 8) >> sh;
        for (int y = 0; y < ph; ++y) std::memcpy(dst + (oy + y) * stride + ox, tmp + y * pw, static_cast<size_t>(pw));
      }
    }
  }

  void set_part_info(int mbx, int mby, const PartRect& r, int dir, const Mv* mv) {
    MbInfo& m = grid_.at(mbx, mby);
    for (int y = 0; y < r.h; ++y)
      for (int x = 0; x < r.w; ++x) {
        const int b = (r.y + y) * 2 + r.x + x;
        m.use[b] = static_cast<uint8_t>(dir);
        m.mv[b][0] = mv[0];
        m.mv[b][1] = mv[1];
      }
  }

  void try_skip(int mbx, int mby, int qp_pred) {
    MbDecision& d = cand_;
    d = MbDecision{};
    d.skip = true;
    d.kind = kMbSkip;
    d.dir[0] = p_.type == kFrameB ? 3 : 1;
    const PartRect r = part_rect(kMbInter16, 0);
    for (int l = 0; l < 2; ++l) d.mv[0][l] = grid_.predict_mv(mbx, mby, r, l);
    build_inter_pred(d, mbx, mby, d.recy, d.recc);
    d.qp = qp_pred;
    d.ssd = ssd(srcy_, 16, d.recy, 16, 16, 16) + ssd(srcc_[0], 8, d.recc[0], 8, 8, 8) +
            ssd(srcc_[1], 8, d.recc[1], 8, 8, 8);
    consider(d, mbx, mby, qp_pred);
  }

  void try_inter(int mbx, int mby, int kind, int qp, int qp_pred) {
    MbDecision& d = cand_;
    d = MbDecision{};
    d.kind = static_cast<uint8_t>(kind);
    reset_mb_info(mbx, mby);
    const Plane* refs[2] = {p_.type == kFrameB ? &p_.ref0->p[0] : &p_.ref1->p[0], &p_.ref1->p[0]};
    const int lists = p_.type == kFrameB ? 2 : 1;
    for (int p = 0; p < part_count(kind); ++p) {
      const PartRect r = part_rect(kind, p);
      Mv best[2];
      int cost[2] = {std::numeric_limits<int>::max(), std::numeric_limits<int>::max()};
      for (int l = 0; l < lists; ++l) {
        Search s{refs[l], srcy_ + r.y * 8 * 16 + r.x * 8, mbx * 16 + r.x * 8, mby * 16 + r.y * 8, r.w * 8, r.h * 8,
                 grid_.predict_mv(mbx, mby, r, l)};
        Mv cands[3];
        int nc = 0;
        cands[nc++] = Mv{};
        if (have16_[l]) cands[nc++] = mv16_[l];
        cost[l] = motion_search(s, cands, nc, best[l]);
      }
      int dir = 1;
      if (lists == 2) {
        dir = cost[1] < cost[0] ? 2 : 1;
        uint8_t avg[256];
        const int w = r.w * 8, h = r.h * 8, x0 = mbx * 16 + r.x * 8, y0 = mby * 16 + r.y * 8;
        int32_t ta[256], tb[256];
        mc_luma(*refs[0], x0, y0, w, h, best[0], ta);
        mc_luma(*refs[1], x0, y0, w, h, best[1], tb);
        finish_bi(ta, tb, w * h, avg);
        const Mv p0 = grid_.predict_mv(mbx, mby, r, 0), p1 = grid_.predict_mv(mbx, mby, r, 1);
        const int bic = satd_block(srcy_ + r.y * 8 * 16 + r.x * 8, 16, avg, w, w, h) + mv_cost(best[0], p0) +
                        mv_cost(best[1], p1);
        if (bic < cost[dir - 1]) dir = 3;
      }
      if (kind == kMbInter16) {
        for (int l = 0; l < 2; ++l) {
          mv16_[l] = best[l];
          have16_[l] = l < lists;
        }
      }
      d.dir[p] = static_cast<uint8_t>(dir);
      Mv mv[2];
      for (int l = 0; l < 2; ++l) {
        if ((dir >> l) & 1) mv[l] = best[l];
        d.mv[p][l] = mv[l];
      }
      set_part_info(mbx, mby, r, dir, mv);
    }
    uint8_t py[256], pc[2][64];
    build_inter_pred(d, mbx, mby, py, pc);
    for (int t = 0; t < 2; ++t) {
      d.t8 = t == 0;
      code_inter_residual(d, py, pc, qp);
      consider(d, mbx, mby, qp_pred);
    }
  }

  // ---- intra ----
  int choose_chroma_mode(int mbx, int mby, uint8_t pc[2][64]) const {
    IntraAvail av{mbw_, mbh_, mby * mbw_ + mbx, 0, true};
    int best = 0, bc = std::numeric_limits<int>::max();
    for (int mode = 0; mode < kNumChromaModes; ++mode) {
      uint8_t t[2][64];
      int c = 0;
      for (int pl = 0; pl < 2; ++pl) {
        predict_intra(out_.recon.p[1 + pl], mbx * 8, mby * 8, 8, mode, av, t[pl]);
        c += satd_block(srcc_[pl], 8, t[pl], 8, 8, 8);
      }
      if (c < bc) {
        bc = c;
        best = mode;
        std::memcpy(pc, t, sizeof(t));
      }
    }
    return best;
  }

  void try_intra(int mbx, int mby, int kind, int qp, int qp_pred, int cmode, const uint8_t pc[2][64]) {
    MbDecision& d = cand_;
    d = MbDecision{};
    d.intra = true;
    d.kind = static_cast<uint8_t>(kind);
    d.t8 = kind != kMbIntra4;
    d.qp = qp;
    d.cmode = cmode;
    reset_mb_info(mbx, mby);
    MbInfo& m = grid_.at(mbx, mby);
    Plane& Y = out_.recon.p[0];
    const int nb = kind == kMbIntra16 ? 1 : (kind == kMbIntra8 ? 4 : 16);
    const int n = kind == kMbIntra16 ? 16 : (kind == kMbIntra8 ? 8 : 4);
    IntraAvail av{mbw_, mbh_, mby * mbw_ + mbx, 0, false};
    for (int k = 0; k < nb; ++k) {
      int x4, y4;
      intra_block_pos(kind, k, x4, y4);
      av.cur_z = k * (n == 16 ? 16 : (n == 8 ? 4 : 1));
      const int x0 = mbx * 16 + x4 * 4, y0 = mby * 16 + y4 * 4;
      const uint8_t* src = srcy_ + y4 * 4 * 16 + x4 * 4;
      const int mpm = grid_.most_probable_mode(mbx, mby, x4, y4);
      uint8_t pred[256], bestp[256];
      int bm = 0, bc = std::numeric_limits<int>::max();
      for (int mode = 0; mode < kNumIntraModes; ++mode) {
        predict_intra(Y, x0, y0, n, mode, av, pred);
        const int c = satd_block(src, 16, pred, n, n, n) + ((lambda_sad_ * (mode == mpm ? 1 : 5)) >> 8);
        if (c < bc) {
          bc = c;
          bm = mode;
          std::memcpy(bestp, pred, static_cast<size_t>(n * n));
        }
      }
      d.bmode[k] = static_cast<int8_t>(bm);
      const int span = n / 4;
      for (int y = 0; y < span; ++y)
        for (int x = 0; x < span; ++x) m.imode[(y4 + y) * 4 + x4 + x] = static_cast<int8_t>(bm);
      uint8_t* rec = d.recy + y4 * 4 * 16 + x4 * 4;
      if (n == 16) {
        for (int q = 0; q < 4; ++q) {
          const int ox = (q & 1) * 8, oy = (q >> 1) * 8;
          if (code_block(src + oy * 16 + ox, 16, bestp + oy * 16 + ox, 16, 8, qp, kDeadzoneIntra, d.luma8[q],
                         rec + oy * 16 + ox, 16))
            d.cbp |= static_cast<uint8_t>(1 << q);
        }
      } else if (n == 8) {
        if (code_block(src, 16, bestp, 8, 8, qp, kDeadzoneIntra, d.luma8[k], rec, 16))
          d.cbp |= static_cast<uint8_t>(1 << k);
      } else {
        const int b = y4 * 4 + x4;
        if (code_block(src, 16, bestp, 4, 4, qp, kDeadzoneIntra, d.luma4[b], rec, 16)) {
          d.has4 |= static_cast<uint16_t>(1 << b);
          d.cbp |= static_cast<uint8_t>(1 << ((y4 >> 1) * 2 + (x4 >> 1)));
        }
      }
      for (int y = 0; y < n; ++y) std::memcpy(Y.row(y0 + y) + x0, rec + y * 16, static_cast<size_t>(n));
    }
    d.ssd = ssd(srcy_, 16, d.recy, 16, 16, 16);
    code_chroma(d, pc, qp, kDeadzoneIntra);
    consider(d, mbx, mby, qp_pred);
  }

  int macroblock(int mbx, int mby, int qp, int qp_pred) {
    load_source(mbx, mby);
    lambda_ = lambda_ssd_q8(qp);
    lambda_sad_ = lambda_sad_q8(qp);
    best_cost_ = kInf;
    have16_[0] = have16_[1] = false;
    reset_mb_info(mbx, mby);
    if (p_.type != kFrameI) {
      try_skip(mbx, mby, qp_pred);
      try_inter(mbx, mby, kMbInter16, qp, qp_pred);
      if (!p_.fast) {
        try_inter(mbx, mby, kMbInter16x8, qp, qp_pred);
        try_inter(mbx, mby, kMbInter8x16, qp, qp_pred);
        if (p_.type == kFrameP) try_inter(mbx, mby, kMbInter8x8, qp, qp_pred);
      }
    }
    uint8_t pc[2][64];
    const int cmode = choose_chroma_mode(mbx, mby, pc);
    try_intra(mbx, mby, kMbIntra16, qp, qp_pred, cmode, pc);
    if (!p_.fast) try_intra(mbx, mby, kMbIntra8, qp, qp_pred, cmode, pc);
    try_intra(mbx, mby, kMbIntra4, qp, qp_pred, cmode, pc);

    // Code the winner for real and store its reconstruction.
    const MbDecision& d = best_;
    reset_mb_info(mbx, mby);
    const uint64_t before = enc_.bytes_so_far();
    const int qp_after = write_mb(enc_, ctx_, grid_, mbx, mby, p_.type, d, qp_pred);
    MbInfo& m = grid_.at(mbx, mby);
    m.kind = d.kind;
    m.intra = d.intra;
    m.t8 = d.skip ? true : d.t8;
    m.qp = static_cast<uint8_t>(qp_after);
    m.nz4 = 0;
    for (int q = 0; q < 4; ++q) {
      if (!((d.cbp >> q) & 1)) continue;
      for (int s = 0; s < 4; ++s) {
        const int b = mb_quad_sub(q, s);
        if (d.t8 || ((d.has4 >> b) & 1)) m.nz4 |= static_cast<uint16_t>(1 << b);
      }
    }
    m.bits = static_cast<uint32_t>((enc_.bytes_so_far() - before) * 8);
    for (int y = 0; y < 16; ++y) std::memcpy(out_.recon.p[0].row(mby * 16 + y) + mbx * 16, d.recy + y * 16, 16);
    for (int c = 0; c < 2; ++c)
      for (int y = 0; y < 8; ++y) std::memcpy(out_.recon.p[1 + c].row(mby * 8 + y) + mbx * 8, d.recc[c] + y * 8, 8);
    return qp_after;
  }

  const FrameEncodeParams& p_;
  FrameEncodeResult& out_;
  int mbw_ = 0, mbh_ = 0;
  MbGrid grid_{nullptr, 0, 0};
  Contexts ctx_{};
  RangeEncoder enc_;
  uint8_t srcy_[256];
  uint8_t srcc_[2][64];
  int64_t lambda_ = 0;
  int lambda_sad_ = 0;
  int64_t best_cost_ = 0;
  MbDecision best_;
  MbDecision cand_;
  Mv mv16_[2];
  bool have16_[2] = {false, false};
};

}  // namespace

void encode_frame(const FrameEncodeParams& p, FrameEncodeResult& out) {
  FrameEncoder fe(p, out);
  fe.run();
}

}  // namespace ks
