#include "decoder.hpp"

#include <cstdint>
#include <cstring>
#include <map>
#include <memory>
#include <utility>
#include <vector>

#include "dsp.hpp"
#include "rangecoder.hpp"

namespace ks {

namespace {

// Residual levels of one macroblock as parsed, before reconstruction.
struct MbResidual {
  int16_t luma4[16][16];  // per 4x4 block (raster index), raster order inside
  int16_t luma8[4][64];   // per 8x8 quadrant
  int16_t chroma[2][4][16];
  uint16_t has4 = 0;
  uint8_t has8 = 0;
  uint8_t hasc[2] = {0, 0};
};

int read_eg(RangeDecoder& rd, int k) {
  int v = 0;
  // At most 24 prefix bins: longer prefixes only occur in malformed streams.
  while (k < 24 && rd.bypass()) {
    v += 1 << k;
    ++k;
  }
  while (k-- > 0) v += rd.bypass() << k;
  return v;
}

int read_mvd(RangeDecoder& rd, Contexts& c, int comp) {
  if (!rd.decode(c.mvd[comp][0])) return 0;
  int mag = 1, k = 0;
  while (k < 8 && rd.decode(c.mvd[comp][1 + (k < 3 ? k : 3)])) {
    ++mag;
    ++k;
  }
  if (k == 8) mag += read_eg(rd, 3);
  return rd.bypass() ? -mag : mag;
}

// Reads one coefficient block into raster-ordered levels.
void read_block(RangeDecoder& rd, Contexts& c, int cat, int16_t* levels) {
  const int n = cat == kCatLuma8 ? 64 : 16;
  const uint8_t* scan = n == 64 ? kScan8 : kScan4;
  bool sig[64] = {};
  int last = n - 1;
  for (int i = 0; i < n - 1; ++i) {
    const int ci = sig_ctx(cat, i);
    if (!rd.decode(c.sig[cat][ci])) continue;
    sig[i] = true;
    if (rd.decode(c.last[cat][ci])) {
      last = i;
      break;
    }
  }
  sig[last] = true;
  std::memset(levels, 0, sizeof(int16_t) * static_cast<size_t>(n));
  int gt1 = 0, eq1 = 0;
  for (int i = last; i >= 0; --i) {
    if (!sig[i]) continue;
    int mag;
    const int ci = gt1 ? 0 : (1 + eq1 < 4 ? 1 + eq1 : 4);
    if (!rd.decode(c.gt1[cat][ci])) {
      mag = 1;
      ++eq1;
    } else {
      int v = 0;
      while (v < 14 && rd.decode(c.lvl[cat][gt1 < 4 ? gt1 : 4])) ++v;
      if (v == 14) v += read_eg(rd, 0);
      mag = v + 2;
      if (mag > 32767) mag = 32767;
      ++gt1;
    }
    levels[scan[i]] = static_cast<int16_t>(rd.bypass() ? -mag : mag);
  }
}

void add_residual(uint8_t* dst, int stride, const uint8_t* pred, int pstride, const int16_t* levels, int n, int qp,
                  bool coded) {
  int16_t coef[64], res[64];
  if (coded) {
    dequantize(levels, coef, n, qp);
    inverse_transform(coef, res, n);
  }
  for (int y = 0; y < n; ++y)
    for (int x = 0; x < n; ++x) dst[y * stride + x] = clip8(pred[y * pstride + x] + (coded ? res[y * n + x] : 0));
}

class FrameDecoder {
 public:
  FrameDecoder(const FrameHeader& fh, Picture& cur, std::vector<MbInfo>& mbs, const Picture* ref0, const Picture* ref1,
               const uint8_t* data, size_t size)
      : fh_(fh), cur_(cur), grid_{mbs.data(), cur.width() / 16, cur.height() / 16}, ref0_(ref0), ref1_(ref1),
        rd_(data, size) {}

  bool run() {
    qp_ = fh_.qp;
    for (int mby = 0; mby < grid_.mbh; ++mby)
      for (int mbx = 0; mbx < grid_.mbw; ++mbx) macroblock(mbx, mby);
    return rd_.overrun() <= 4;
  }

 private:
  void macroblock(int mbx, int mby) {
    MbInfo& m = grid_.at(mbx, mby);
    m = MbInfo{};
    for (int8_t& v : m.imode) v = -1;
    const uint64_t bits0 = rd_.bits_consumed();
    const int slot = fh_.type == kFrameB ? 1 : 0;
    if (fh_.type != kFrameI && rd_.decode(ctx_.skip[slot][grid_.skip_ctx(mbx, mby)])) {
      m.skip = true;
      m.kind = kMbSkip;
      m.qp = static_cast<uint8_t>(qp_);
      m.t8 = true;
      const PartRect r = part_rect(kMbInter16, 0);
      const int dir = fh_.type == kFrameB ? 3 : 1;
      for (int l = 0; l < 2; ++l)
        if ((dir >> l) & 1) set_part_mv(m, r, l, grid_.predict_mv(mbx, mby, r, l));
      for (int b = 0; b < 4; ++b) m.use[b] = static_cast<uint8_t>(dir);
      inter_predict(mbx, mby, m);
      m.bits = static_cast<uint32_t>(rd_.bits_consumed() - bits0);
      return;
    }
    const bool intra = fh_.type == kFrameI || rd_.decode(ctx_.intra[slot]);
    int cmode = 0;
    if (intra) {
      m.intra = true;
      if (!rd_.decode(ctx_.itype[0]))
        m.kind = kMbIntra16;
      else
        m.kind = rd_.decode(ctx_.itype[1]) ? kMbIntra4 : kMbIntra8;
      const int nb = m.kind == kMbIntra16 ? 1 : (m.kind == kMbIntra8 ? 4 : 16);
      const int span = m.kind == kMbIntra16 ? 4 : (m.kind == kMbIntra8 ? 2 : 1);
      for (int k = 0; k < nb; ++k) {
        int x4, y4;
        block_pos(m.kind, k, x4, y4);
        const int mpm = grid_.most_probable_mode(mbx, mby, x4, y4);
        int mode;
        if (rd_.decode(ctx_.mpm)) {
          mode = mpm;
        } else {
          int rem = 0;
          for (int b = 0; b < 4; ++b) rem = (rem << 1) | rd_.bypass();
          if (rem > kNumIntraModes - 2) rem = kNumIntraModes - 2;
          mode = rem < mpm ? rem : rem + 1;
        }
        for (int y = 0; y < span; ++y)
          for (int x = 0; x < span; ++x) m.imode[(y4 + y) * 4 + x4 + x] = static_cast<int8_t>(mode);
      }
      cmode = rd_.decode(ctx_.cmode[0]) * 2;
      cmode += rd_.decode(ctx_.cmode[1]);
      m.t8 = m.kind != kMbIntra4;
    } else {
      if (fh_.type == kFrameP) {
        if (!rd_.decode(ctx_.ppart[0]))
          m.kind = kMbInter16;
        else if (!rd_.decode(ctx_.ppart[1]))
          m.kind = kMbInter16x8;
        else
          m.kind = rd_.decode(ctx_.ppart[2]) ? kMbInter8x8 : kMbInter8x16;
      } else {
        if (!rd_.decode(ctx_.bpart[0]))
          m.kind = kMbInter16;
        else
          m.kind = rd_.decode(ctx_.bpart[1]) ? kMbInter8x16 : kMbInter16x8;
      }
      for (int p = 0; p < part_count(m.kind); ++p) {
        int dir = 1;
        if (fh_.type == kFrameB) {
          if (!rd_.decode(ctx_.bdir[0]))
            dir = 3;
          else
            dir = rd_.decode(ctx_.bdir[1]) ? 2 : 1;
        }
        const PartRect r = part_rect(m.kind, p);
        for (int l = 0; l < 2; ++l) {
          if (!((dir >> l) & 1)) continue;
          const Mv pred = grid_.predict_mv(mbx, mby, r, l);
          const int dx = read_mvd(rd_, ctx_, 0);
          const int dy = read_mvd(rd_, ctx_, 1);
          set_part_mv(m, r, l, clamp_mv(pred.x + dx, pred.y + dy));
        }
        for (int y = 0; y < r.h; ++y)
          for (int x = 0; x < r.w; ++x) m.use[(r.y + y) * 2 + r.x + x] = static_cast<uint8_t>(dir);
      }
      m.t8 = rd_.decode(ctx_.t8);
    }
    uint8_t cbp = 0;
    for (int q = 0; q < 4; ++q) cbp |= static_cast<uint8_t>(rd_.decode(ctx_.cbp[grid_.cbp_ctx(mbx, mby, q, cbp)]) << q);
    cbp |= static_cast<uint8_t>(rd_.decode(ctx_.cbpc[0]) << 4);
    cbp |= static_cast<uint8_t>(rd_.decode(ctx_.cbpc[1]) << 5);
    if (cbp && rd_.decode(ctx_.dqp[0])) {
      const bool neg = rd_.bypass();
      int mag = 1;
      while (mag < 26 && rd_.decode(ctx_.dqp[1])) ++mag;
      qp_ = clip3(0, kMaxQp, qp_ + (neg ? -mag : mag));
    }
    m.qp = static_cast<uint8_t>(qp_);
    m.cbp = cbp;
    MbResidual& rs = res_;
    rs.has4 = 0;
    rs.has8 = 0;
    rs.hasc[0] = rs.hasc[1] = 0;
    for (int q = 0; q < 4; ++q) {
      if (!((cbp >> q) & 1)) continue;
      if (m.t8) {
        read_block(rd_, ctx_, kCatLuma8, rs.luma8[q]);
        rs.has8 |= static_cast<uint8_t>(1 << q);
        for (int s = 0; s < 4; ++s) m.nz4 |= static_cast<uint16_t>(1 << quad_sub(q, s));
      } else {
        for (int s = 0; s < 4; ++s) {
          if (!rd_.decode(ctx_.cbf[0])) continue;
          const int b = quad_sub(q, s);
          read_block(rd_, ctx_, kCatLuma4, rs.luma4[b]);
          rs.has4 |= static_cast<uint16_t>(1 << b);
        }
        m.nz4 |= rs.has4 & quad_mask(q);
      }
    }
    for (int c = 0; c < 2; ++c) {
      if (!((cbp >> (4 + c)) & 1)) continue;
      for (int b = 0; b < 4; ++b)
        if (rd_.decode(ctx_.cbf[1])) {
          read_block(rd_, ctx_, kCatChroma, rs.chroma[c][b]);
          rs.hasc[c] |= static_cast<uint8_t>(1 << b);
        }
    }
    m.bits = static_cast<uint32_t>(rd_.bits_consumed() - bits0);
    if (intra)
      intra_reconstruct(mbx, mby, m, cmode);
    else
      inter_predict(mbx, mby, m);
  }

  static int quad_sub(int q, int s) { return ((q >> 1) * 2 + (s >> 1)) * 4 + (q & 1) * 2 + (s & 1); }
  static uint16_t quad_mask(int q) {
    uint16_t mk = 0;
    for (int s = 0; s < 4; ++s) mk |= static_cast<uint16_t>(1 << quad_sub(q, s));
    return mk;
  }
  static void block_pos(int kind, int k, int& x4, int& y4) {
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
  static void set_part_mv(MbInfo& m, const PartRect& r, int list, Mv mv) {
    for (int y = 0; y < r.h; ++y)
      for (int x = 0; x < r.w; ++x) m.mv[(r.y + y) * 2 + r.x + x][list] = mv;
  }

  // Adds the luma residual of macroblock (mbx, mby) to a 16x16 prediction and stores it.
  void store_luma(int mbx, int mby, const MbInfo& m, const uint8_t* pred) {
    Plane& Y = cur_.p[0];
    uint8_t* dst = Y.row(mby * 16) + mbx * 16;
    if (m.t8) {
      for (int q = 0; q < 4; ++q) {
        const int ox = (q & 1) * 8, oy = (q >> 1) * 8;
        add_residual(dst + oy * Y.w + ox, Y.w, pred + oy * 16 + ox, 16, res_.luma8[q], 8, m.qp, (res_.has8 >> q) & 1);
      }
    } else {
      for (int b = 0; b < 16; ++b) {
        const int ox = (b & 3) * 4, oy = (b >> 2) * 4;
        add_residual(dst + oy * Y.w + ox, Y.w, pred + oy * 16 + ox, 16, res_.luma4[b], 4, m.qp, (res_.has4 >> b) & 1);
      }
    }
  }
  void store_chroma(int mbx, int mby, const MbInfo& m, const uint8_t pred[2][64]) {
    for (int c = 0; c < 2; ++c) {
      Plane& C = cur_.p[1 + c];
      uint8_t* dst = C.row(mby * 8) + mbx * 8;
      for (int b = 0; b < 4; ++b) {
        const int ox = (b & 1) * 4, oy = (b >> 1) * 4;
        add_residual(dst + oy * C.w + ox, C.w, pred[c] + oy * 8 + ox, 8, res_.chroma[c][b], 4, chroma_qp(m.qp),
                     (res_.hasc[c] >> b) & 1);
      }
    }
  }

  void inter_predict(int mbx, int mby, const MbInfo& m) {
    uint8_t pl[256], pc[2][64];
    int32_t a[256], b[256];
    const Picture* refs[2] = {fh_.type == kFrameB ? ref0_ : ref1_, ref1_};
    for (int p = 0; p < part_count(m.kind); ++p) {
      const PartRect r = part_rect(m.kind, p);
      const int bi = r.y * 2 + r.x, dir = m.use[bi];
      const int w = r.w * 8, h = r.h * 8, x0 = mbx * 16 + r.x * 8, y0 = mby * 16 + r.y * 8;
      uint8_t tmp[256];
      for (int plane = 0; plane < 3; ++plane) {
        const int sh = plane ? 1 : 0, pw = w >> sh, ph = h >> sh;
        int32_t* outs[2] = {a, b};
        int used = 0;
        for (int l = 0; l < 2; ++l) {
          if (!((dir >> l) & 1)) continue;
          if (plane == 0)
            mc_luma(refs[l]->p[0], x0, y0, pw, ph, m.mv[bi][l], outs[used]);
          else
            mc_chroma(refs[l]->p[plane], x0 >> 1, y0 >> 1, pw, ph, m.mv[bi][l], outs[used]);
          ++used;
        }
        if (used == 2)
          finish_bi(a, b, pw * ph, tmp);
        else
          finish_uni(a, pw * ph, tmp);
        uint8_t* dst = plane == 0 ? pl : pc[plane - 1];
        const int stride = plane == 0 ? 16 : 8, ox = (r.x * 8) >> sh, oy = (r.y * 8) >> sh;
        for (int y = 0; y < ph; ++y) std::memcpy(dst + (oy + y) * stride + ox, tmp + y * pw, static_cast<size_t>(pw));
      }
    }
    if (m.skip) {
      res_.has4 = 0;
      res_.has8 = 0;
      res_.hasc[0] = res_.hasc[1] = 0;
    }
    store_luma(mbx, mby, m, pl);
    store_chroma(mbx, mby, m, pc);
  }

  void intra_reconstruct(int mbx, int mby, const MbInfo& m, int cmode) {
    Plane& Y = cur_.p[0];
    IntraAvail av{grid_.mbw, grid_.mbh, mby * grid_.mbw + mbx, 0, false};
    const int nb = m.kind == kMbIntra16 ? 1 : (m.kind == kMbIntra8 ? 4 : 16);
    const int n = m.kind == kMbIntra16 ? 16 : (m.kind == kMbIntra8 ? 8 : 4);
    uint8_t pred[256];
    for (int k = 0; k < nb; ++k) {
      int x4, y4;
      block_pos(m.kind, k, x4, y4);
      av.cur_z = k * (n == 16 ? 16 : (n == 8 ? 4 : 1));
      const int x0 = mbx * 16 + x4 * 4, y0 = mby * 16 + y4 * 4;
      predict_intra(Y, x0, y0, n, m.imode[y4 * 4 + x4], av, pred);
      uint8_t* dst = Y.row(y0) + x0;
      if (n == 16) {
        for (int q = 0; q < 4; ++q) {
          const int ox = (q & 1) * 8, oy = (q >> 1) * 8;
          add_residual(dst + oy * Y.w + ox, Y.w, pred + oy * 16 + ox, 16, res_.luma8[q], 8, m.qp, (res_.has8 >> q) & 1);
        }
      } else if (n == 8) {
        add_residual(dst, Y.w, pred, 8, res_.luma8[k], 8, m.qp, (res_.has8 >> k) & 1);
      } else {
        const int b = y4 * 4 + x4;
        add_residual(dst, Y.w, pred, 4, res_.luma4[b], 4, m.qp, (res_.has4 >> b) & 1);
      }
    }
    uint8_t pc[2][64];
    IntraAvail cav{grid_.mbw, grid_.mbh, mby * grid_.mbw + mbx, 0, true};
    for (int c = 0; c < 2; ++c) predict_intra(cur_.p[1 + c], mbx * 8, mby * 8, 8, cmode, cav, pc[c]);
    store_chroma(mbx, mby, m, pc);
  }

  const FrameHeader& fh_;
  Picture& cur_;
  MbGrid grid_;
  const Picture* ref0_;
  const Picture* ref1_;
  RangeDecoder rd_;
  Contexts ctx_{};
  int qp_ = 0;
  MbResidual res_{};
};

void crop(const Picture& src, const SeqHeader& seq, Picture& dst) {
  dst.alloc(seq.width, seq.height);
  for (int c = 0; c < 3; ++c)
    for (int y = 0; y < dst.p[c].h; ++y)
      std::memcpy(dst.p[c].row(y), src.p[c].row(y), static_cast<size_t>(dst.p[c].w));
}

uint32_t read32(const uint8_t* d) {
  return (static_cast<uint32_t>(d[0]) << 24) | (static_cast<uint32_t>(d[1]) << 16) |
         (static_cast<uint32_t>(d[2]) << 8) | d[3];
}

}  // namespace

DecodeSummary decode_stream(const uint8_t* data, size_t size, const FrameSink& sink, const DecodeOptions& opt) {
  DecodeSummary sum;
  if (!parse_seq_header(data, size, sum.seq)) return sum;
  const SeqHeader& seq = sum.seq;
  if (seq.coded_width() * seq.coded_height() > opt.max_luma_samples) return sum;
  sum.header_ok = true;
  const int cw = seq.coded_width(), ch = seq.coded_height();
  Picture gray;
  gray.alloc(cw, ch);
  std::shared_ptr<Picture> anchor_old, anchor_new;
  struct Pending {
    Picture pic;
    FrameInfo info;
  };
  std::map<uint32_t, Pending> reorder;
  uint32_t next_poc = 0;
  auto emit_ready = [&](bool flush) {
    for (;;) {
      if (reorder.empty()) return;
      auto it = reorder.find(next_poc);
      if (it == reorder.end()) {
        if (!flush && reorder.size() <= 8) return;
        it = reorder.begin();
      }
      sink(it->second.pic, it->second.info);
      next_poc = it->first + 1;
      reorder.erase(it);
    }
  };
  size_t pos = kSeqHeaderBytes;
  while (pos + 4 <= size && sum.frames_decoded < opt.max_frames) {
    const uint32_t len = read32(data + pos);
    pos += 4;
    const size_t avail = size - pos;
    const size_t take = len < avail ? len : avail;
    FrameHeader fh;
    if (!parse_frame_header(data + pos, take, fh)) {
      ++sum.frames_damaged;
      pos += take;
      continue;
    }
    auto cur = std::make_shared<Picture>();
    cur->alloc(cw, ch);
    FrameInfo info;
    info.type = fh.type;
    info.poc = fh.poc;
    info.qp = fh.qp;
    info.bytes = take + 4;
    info.mbw = cw / 16;
    info.mbh = ch / 16;
    info.mbs.resize(static_cast<size_t>(info.mbw) * static_cast<size_t>(info.mbh));
    const Picture* r0 = anchor_old ? anchor_old.get() : &gray;
    const Picture* r1 = anchor_new ? anchor_new.get() : &gray;
    FrameDecoder fd(fh, *cur, info.mbs, r0, r1, data + pos + kFrameHeaderBytes, take - kFrameHeaderBytes);
    info.damaged = !fd.run() || take < len;
    if (info.damaged) ++sum.frames_damaged;
    if (fh.deblock) deblock_picture(*cur, info.mbs.data(), info.mbw, info.mbh);
    pos += take;
    ++sum.frames_decoded;
    if (fh.type != kFrameB) {
      anchor_old = anchor_new;
      anchor_new = cur;
    }
    Pending pend;
    crop(*cur, seq, pend.pic);
    pend.info = std::move(info);
    reorder[fh.poc] = std::move(pend);
    emit_ready(false);
  }
  emit_ready(true);
  return sum;
}

}  // namespace ks
