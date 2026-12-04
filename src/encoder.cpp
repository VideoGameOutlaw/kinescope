#include "encoder.hpp"

#include <cstdint>
#include <cstring>
#include <utility>
#include <vector>

#include "dsp.hpp"
#include "frame_encoder.hpp"
#include "rangecoder.hpp"
#include "syntax.hpp"

namespace ks {

namespace {

Plane half_luma(const Picture& p) {
  Plane h;
  h.alloc(p.width() / 2, p.height() / 2);
  for (int y = 0; y < h.h; ++y)
    for (int x = 0; x < h.w; ++x) {
      const Plane& Y = p.p[0];
      h.row(y)[x] = static_cast<uint8_t>(
          (Y.at(2 * x, 2 * y) + Y.at(2 * x + 1, 2 * y) + Y.at(2 * x, 2 * y + 1) + Y.at(2 * x + 1, 2 * y + 1) + 2) >> 2);
    }
  return h;
}

Picture pad_to_coded(const Picture& src) {
  const int cw = (src.width() + 15) & ~15, ch = (src.height() + 15) & ~15;
  Picture out;
  out.alloc(cw, ch);
  for (int c = 0; c < 3; ++c)
    for (int y = 0; y < out.p[c].h; ++y)
      for (int x = 0; x < out.p[c].w; ++x) out.p[c].row(y)[x] = src.p[c].clamped(x, y);
  return out;
}

Picture crop_to(const Picture& src, int w, int h) {
  Picture out;
  out.alloc(w, h);
  for (int c = 0; c < 3; ++c)
    for (int y = 0; y < out.p[c].h; ++y)
      std::memcpy(out.p[c].row(y), src.p[c].row(y), static_cast<size_t>(out.p[c].w));
  return out;
}

// qstep(qp) = 2^((qp - 4) / 6), in 1/256.
int64_t qstep_q8(int qp) {
  static const int base[6] = {256, 287, 323, 362, 406, 456};
  const int t = clip3(0, kMaxQp, qp) + 2;
  const int e = t / 6 - 1;
  const int64_t v = base[t % 6];
  return e >= 0 ? v << e : v >> 1;
}

class RateControl {
 public:
  RateControl(const EncoderConfig& cfg, int fps_num, int fps_den, const std::vector<uint8_t>& types)
      : cfg_(cfg), intra_only_(cfg.keyint <= 1) {
    if (cfg.bitrate_kbps > 0) {
      bpf_ = static_cast<int64_t>(cfg.bitrate_kbps) * 1000 * fps_den / fps_num;
      vbv_size_ = static_cast<int64_t>(cfg.vbv_kbits > 0 ? cfg.vbv_kbits : cfg.bitrate_kbps) * 1000;
      vbv_fill_ = vbv_size_ * 9 / 10;
      int64_t wsum = 0;
      for (uint8_t t : types) wsum += weight(t);
      wavg_q8_ = types.empty() ? 256 : (wsum * 256) / static_cast<int64_t>(types.size());
    }
  }

  int pick(FrameType t, int64_t cplx) {
    if (cplx < 1) cplx = 1;
    int qp;
    if (cfg_.bitrate_kbps > 0) {
      qp = pick_abr(t, cplx);
    } else if (cfg_.crf >= 0) {
      int64_t& avg = avg_cplx_[t];
      if (avg == 0) avg = cplx;
      const int64_t d = static_cast<int64_t>(log2_q16(clamp32(cplx))) - static_cast<int64_t>(log2_q16(clamp32(avg)));
      const int64_t num = d * 24;
      const int delta = static_cast<int>((num >= 0 ? num + 327680 : num - 327680) / 655360);
      qp = cfg_.crf + offset(t) + clip3(-4, 4, delta);
      avg = (3 * avg + cplx) / 4;
    } else {
      qp = cfg_.qp + offset(t);
    }
    return clip3(0, kMaxQp, qp);
  }

  // Returns the VBV fill after the frame.
  int64_t update(FrameType t, int qp, int64_t cplx, int64_t bits) {
    if (cfg_.bitrate_kbps <= 0) return 0;
    if (cplx < 1) cplx = 1;
    const int64_t measured = bits * qstep_q8(qp) / cplx;
    coeff_[t] = coeff_[t] > 0 ? (coeff_[t] + measured + 1) / 2 : (measured > 0 ? measured : 1);
    last_qp_[t] = qp;
    spent_ += bits;
    ++frames_;
    vbv_fill_ -= bits;
    if (vbv_fill_ < 0) {
      ++underflows_;
      vbv_fill_ = 0;
    }
    vbv_fill_ += bpf_;
    if (vbv_fill_ > vbv_size_) vbv_fill_ = vbv_size_;
    return vbv_fill_;
  }
  int underflows() const { return underflows_; }

 private:
  static uint32_t clamp32(int64_t v) { return static_cast<uint32_t>(v > 0x7FFFFFFF ? 0x7FFFFFFF : v); }
  static int64_t weight(uint8_t t) { return t == kFrameI ? 6 : (t == kFrameP ? 2 : 1); }
  int offset(FrameType t) const {
    if (intra_only_) return 0;
    return t == kFrameI ? -3 : (t == kFrameB ? 2 : 0);
  }
  int64_t predict(FrameType t, int qp, int64_t cplx) const {
    int64_t c = coeff_[t];
    if (c <= 0) c = coeff_[kFrameP] > 0 ? coeff_[kFrameP] : (coeff_[kFrameI] > 0 ? coeff_[kFrameI] : 256);
    return c * cplx / qstep_q8(qp);
  }
  int pick_abr(FrameType t, int64_t cplx) {
    int64_t target = bpf_ * weight(t) * 256 / wavg_q8_;
    const int64_t wanted = bpf_ * frames_;
    int64_t adjusted = target + (wanted - spent_) / 8;
    if (adjusted < target / 4) adjusted = target / 4;
    int qp = kMaxQp;
    for (int q = 1; q <= kMaxQp; ++q)
      if (predict(t, q, cplx) <= adjusted) {
        qp = q;
        break;
      }
    if (last_qp_[t] >= 0) qp = clip3(last_qp_[t] - 4, last_qp_[t] + 4, qp);
    while (qp < kMaxQp && vbv_fill_ - predict(t, qp, cplx) < vbv_size_ / 10) ++qp;
    return qp;
  }

  const EncoderConfig& cfg_;
  bool intra_only_;
  int64_t bpf_ = 0, vbv_size_ = 0, vbv_fill_ = 0, wavg_q8_ = 256;
  int64_t spent_ = 0, frames_ = 0;
  int64_t coeff_[3] = {0, 0, 0};
  int last_qp_[3] = {-1, -1, -1};
  int64_t avg_cplx_[3] = {0, 0, 0};
  int underflows_ = 0;
};

}  // namespace

std::vector<FrameCost> analyse_costs(const std::vector<Picture>& frames) {
  std::vector<FrameCost> out(frames.size());
  Plane prev;
  for (size_t i = 0; i < frames.size(); ++i) {
    const Plane cur = half_luma(frames[i]);
    int64_t intra = 0, inter = 0, inter_dc = 0;
    for (int by = 0; by + 8 <= cur.h; by += 8)
      for (int bx = 0; bx + 8 <= cur.w; bx += 8) {
        int sum = 0;
        for (int y = 0; y < 8; ++y)
          for (int x = 0; x < 8; ++x) sum += cur.at(bx + x, by + y);
        const int mean = (sum + 32) >> 6;
        int ic = 0;
        for (int y = 0; y < 8; ++y)
          for (int x = 0; x < 8; ++x) ic += iabs(cur.at(bx + x, by + y) - mean);
        ic += 16;
        intra += ic;
        if (i == 0) continue;
        int best = ic, bdx = 0, bdy = 0;
        for (int dy = -4; dy <= 4; ++dy)
          for (int dx = -4; dx <= 4; ++dx) {
            int sad = 0;
            for (int y = 0; y < 8 && sad < best; ++y)
              for (int x = 0; x < 8; ++x) sad += iabs(cur.at(bx + x, by + y) - prev.clamped(bx + x + dx, by + y + dy));
            if (sad < best) {
              best = sad;
              bdx = dx;
              bdy = dy;
            }
          }
        inter += best;
        // The same match with the mean difference removed: a fade changes the mean, a cut does not
        // leave a good match at all.
        int rsum = 0;
        for (int y = 0; y < 8; ++y)
          for (int x = 0; x < 8; ++x) rsum += prev.clamped(bx + x + bdx, by + y + bdy);
        const int shift = mean - ((rsum + 32) >> 6);
        int dc = 0;
        for (int y = 0; y < 8; ++y)
          for (int x = 0; x < 8; ++x)
            dc += iabs(cur.at(bx + x, by + y) - prev.clamped(bx + x + bdx, by + y + bdy) - shift);
        inter_dc += dc < ic ? dc : ic;
      }
    out[i].intra = intra;
    out[i].inter = i == 0 ? intra : inter;
    out[i].inter_dc = i == 0 ? intra : inter_dc;
    prev = cur;
  }
  return out;
}

std::vector<uint8_t> detect_scene_cuts(const std::vector<FrameCost>& costs) {
  std::vector<uint8_t> cuts(costs.size(), 0);
  for (size_t i = 1; i < costs.size(); ++i)
    // A cut when prediction from the previous frame, allowing for a change of brightness, saves
    // less than 30% against intra coding.
    cuts[i] = costs[i].inter_dc * 10 > costs[i].intra * 7;
  return cuts;
}

void plan_gop(const std::vector<uint8_t>& cuts, int bframes, int keyint, std::vector<uint8_t>& types,
              std::vector<int>& order) {
  const int n = static_cast<int>(cuts.size());
  types.assign(cuts.size(), kFrameB);
  order.clear();
  if (n == 0) return;
  if (keyint < 1) keyint = 1;
  if (bframes < 0) bframes = 0;
  types[0] = kFrameI;
  order.push_back(0);
  int last = 0, last_i = 0;
  while (last < n - 1) {
    int anchor = last + bframes + 1;
    if (anchor > n - 1) anchor = n - 1;
    if (anchor - last_i > keyint) anchor = last_i + keyint;
    int cut = -1;
    for (int c = last + 1; c <= anchor; ++c)
      if (cuts[static_cast<size_t>(c)]) {
        cut = c;
        break;
      }
    uint8_t type;
    if (cut == last + 1) {
      anchor = cut;
      type = kFrameI;
    } else if (cut > 0) {
      anchor = cut - 1;
      type = kFrameP;
    } else {
      type = anchor - last_i >= keyint ? kFrameI : kFrameP;
    }
    types[static_cast<size_t>(anchor)] = type;
    if (type == kFrameI) last_i = anchor;
    order.push_back(anchor);
    for (int b = last + 1; b < anchor; ++b) order.push_back(b);
    last = anchor;
  }
}

EncodeResult encode_sequence(const std::vector<Picture>& frames, int fps_num, int fps_den, const EncoderConfig& cfg) {
  EncodeResult res;
  if (frames.empty()) return res;
  const int w = frames[0].width(), h = frames[0].height();
  // Only sizes a decoder accepts (docs/BITSTREAM.md, section 1.1); otherwise no stream at all.
  if (w < 2 || h < 2 || (w & 1) || (h & 1) || w > kMaxDimension || h > kMaxDimension ||
      ((w + 15) & ~15) * ((h + 15) & ~15) > kMaxLumaSamples || fps_num < 1 || fps_num > 65535 || fps_den < 1 ||
      fps_den > 65535)
    return res;
  for (const Picture& f : frames)
    if (f.width() != w || f.height() != h) return res;
  SeqHeader seq;
  seq.width = w;
  seq.height = h;
  seq.fps_num = fps_num;
  seq.fps_den = fps_den;
  write_seq_header(seq, res.stream);

  std::vector<Picture> padded;
  padded.reserve(frames.size());
  for (const Picture& f : frames) padded.push_back(pad_to_coded(f));
  const std::vector<FrameCost> costs = analyse_costs(padded);
  std::vector<uint8_t> cuts = cfg.scenecut ? detect_scene_cuts(costs) : std::vector<uint8_t>(frames.size(), 0);
  std::vector<uint8_t> types;
  std::vector<int> order;
  const int bframes = cfg.keyint <= 1 ? 0 : cfg.bframes;
  plan_gop(cuts, bframes, cfg.keyint, types, order);

  RateControl rc(cfg, fps_num, fps_den, types);
  Picture gray;
  gray.alloc(seq.coded_width(), seq.coded_height());
  Picture ref_old = gray, ref_new = gray;
  res.recon.resize(frames.size());
  for (int idx : order) {
    const size_t i = static_cast<size_t>(idx);
    const FrameType t = static_cast<FrameType>(types[i]);
    const int64_t cplx = t == kFrameI ? costs[i].intra : costs[i].inter;
    FrameEncodeParams p;
    p.type = t;
    p.poc = static_cast<uint32_t>(idx);
    p.qp = rc.pick(t, cplx);
    p.deblock = cfg.deblock;
    p.aq = cfg.aq;
    p.fast = cfg.fast;
    p.src = &padded[i];
    p.ref0 = &ref_old;
    p.ref1 = &ref_new;
    FrameEncodeResult fr;
    encode_frame(p, fr);
    const uint32_t len = static_cast<uint32_t>(fr.packet.size());
    for (int s = 24; s >= 0; s -= 8) res.stream.push_back(static_cast<uint8_t>(len >> s));
    res.stream.insert(res.stream.end(), fr.packet.begin(), fr.packet.end());
    FrameStat st;
    st.poc = p.poc;
    st.type = t;
    st.qp = p.qp;
    st.bytes = fr.packet.size() + 4;
    st.vbv_fill = rc.update(t, p.qp, cplx, static_cast<int64_t>(st.bytes) * 8);
    res.stats.push_back(st);
    res.recon[i] = crop_to(fr.recon, w, h);
    if (t != kFrameB) {
      ref_old = std::move(ref_new);
      ref_new = std::move(fr.recon);
    }
  }
  res.vbv_underflows = rc.underflows();
  return res;
}

}  // namespace ks
