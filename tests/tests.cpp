// Kinescope tests. Usage: ks_tests [source-dir] (the directory holding conformance/).
// Each test checks a known truth: an exact value, an independent reference, or a decoded MD5.
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "src/decoder.hpp"
#include "src/dsp.hpp"
#include "src/encoder.hpp"
#include "src/media.hpp"
#include "src/rangecoder.hpp"
#include "src/syntax.hpp"

using namespace ks;

namespace {

int g_failures = 0;
std::string g_root = ".";

#define CHECK(cond)                                                          \
  do {                                                                       \
    if (!(cond)) {                                                           \
      std::printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);          \
      ++g_failures;                                                          \
    }                                                                        \
  } while (0)

struct Rng {
  uint64_t s;
  uint32_t next() {
    s ^= s << 13;
    s ^= s >> 7;
    s ^= s << 17;
    return static_cast<uint32_t>(s >> 11);
  }
  int range(int lo, int hi) {
    const uint32_t r = next();
    return lo + static_cast<int>(r % static_cast<uint32_t>(hi - lo + 1));
  }
};

std::vector<Picture> decode_all(const std::vector<uint8_t>& s, std::vector<uint32_t>* pocs = nullptr,
                                DecodeSummary* sum = nullptr) {
  std::vector<Picture> out;
  const DecodeSummary r = decode_stream(s.data(), s.size(), [&](const Picture& p, const FrameInfo& f) {
    out.push_back(p);
    if (pocs) pocs->push_back(f.poc);
  });
  if (sum) *sum = r;
  return out;
}

void test_range_coder() {
  Rng rng{12345};
  std::vector<int> bins, kinds;
  for (int i = 0; i < 200000; ++i) {
    const int kind = rng.range(0, 4);  // 0..3 contexts with skewed sources, 4 bypass
    const int skew = kind == 0 ? 2 : (kind == 1 ? 50 : (kind == 2 ? 97 : 80));
    const int bit = rng.range(0, 99) < skew ? 1 : 0;
    bins.push_back(bit);
    kinds.push_back(kind);
  }
  RangeEncoder enc;
  Prob ctx[4];
  for (size_t i = 0; i < bins.size(); ++i)
    if (kinds[i] == 4) enc.bypass(bins[i]);
    else enc.encode(bins[i], ctx[kinds[i]]);
  enc.finish();
  RangeDecoder dec(enc.out().data(), enc.out().size());
  Prob dctx[4];
  bool same = true;
  for (size_t i = 0; i < bins.size() && same; ++i)
    same = (kinds[i] == 4 ? dec.bypass() : dec.decode(dctx[kinds[i]])) == bins[i];
  CHECK(same);
  CHECK(dec.overrun() <= 4);
  // Adaptive contexts must beat one bit per bin on skewed sources: entropy of this mix is ~0.47.
  CHECK(enc.out().size() * 8 < bins.size() * 62 / 100);
  CHECK(bin_cost_q8(16384) == 256);
  CHECK(bin_cost_q8(8192) == 512);
  CHECK(log2_q16(8) == (3u << 16));
  CHECK(std::fabs(static_cast<double>(log2_q16(3)) / 65536.0 - 1.5849625) < 1e-4);
}

double dct_basis(int n, int k, int i) {
  const double pi = 3.14159265358979323846;
  return (k == 0 ? std::sqrt(1.0 / n) : std::sqrt(2.0 / n)) * std::cos(pi * (2 * i + 1) * k / (2.0 * n));
}

void test_transforms() {
  Rng rng{777};
  for (int n : {4, 8}) {
    int worst_fwd = 0, worst_inv = 0, worst_rt = 0;
    for (int trial = 0; trial < 2000; ++trial) {
      int16_t x[64], c[64], r[64];
      for (int i = 0; i < n * n; ++i) x[i] = static_cast<int16_t>(rng.range(-255, 255));
      forward_transform(x, c, n);
      // Reference: the same integer matrix applied in double precision with one final scaling;
      // the integer path rounds twice, so it may differ by one.
      for (int k = 0; k < n; ++k)
        for (int l = 0; l < n; ++l) {
          double s = 0;
          for (int i = 0; i < n; ++i)
            for (int j = 0; j < n; ++j)
              s += static_cast<double>(n == 8 ? kTransform8[k][i] : kTransform8[2 * k][i]) *
                   (n == 8 ? kTransform8[l][j] : kTransform8[2 * l][j]) * x[i * n + j];
          const int d = static_cast<int>(std::lround(std::fabs(s / (n == 8 ? 2048.0 : 512.0) - c[k * n + l])));
          if (d > worst_fwd) worst_fwd = d;
        }
      inverse_transform(c, r, n);
      for (int i = 0; i < n * n; ++i) worst_rt = std::max(worst_rt, std::abs(r[i] - x[i]));
      // Inverse against the floating inverse of random coefficients.
      int16_t q[64], y[64];
      for (int i = 0; i < n * n; ++i) q[i] = static_cast<int16_t>(rng.range(-600, 600));
      inverse_transform(q, y, n);
      for (int i = 0; i < n; ++i)
        for (int j = 0; j < n; ++j) {
          double s = 0;
          for (int k = 0; k < n; ++k)
            for (int l = 0; l < n; ++l) s += dct_basis(n, k, i) * dct_basis(n, l, j) * q[k * n + l];
          const int d = static_cast<int>(std::lround(std::fabs(s * n / 128.0 - y[i * n + j])));
          if (d > worst_inv) worst_inv = d;
        }
    }
    std::printf("  transform %dx%d: worst |int - float| forward %d, inverse %d, round trip %d\n", n, n, worst_fwd,
                worst_inv, worst_rt);
    CHECK(worst_fwd <= 1);
    // The integer matrix is the DCT-II scaled by 64 sqrt(n), each entry within 1.5.
    double worst_m = 0;
    for (int k = 0; k < n; ++k)
      for (int i = 0; i < n; ++i) {
        const int m = n == 8 ? kTransform8[k][i] : kTransform8[2 * k][i];
        worst_m = std::max(worst_m, std::fabs(m - 64.0 * std::sqrt(static_cast<double>(n)) * dct_basis(n, k, i)));
      }
    CHECK(worst_m < 1.5);
    CHECK(worst_inv <= 2);
    CHECK(worst_rt <= 2);
  }
  // Quantisation: one step at qp 4 is 1, and the step doubles every 6.
  int16_t c[16] = {}, l[16], d[16];
  c[0] = 32 * 40;  // forward scale of a 4x4 block is 32
  quantize(c, l, 4, 4, 0);
  CHECK(l[0] == 40);
  quantize(c, l, 4, 10, 0);
  CHECK(l[0] == 20);
  dequantize(l, d, 4, 10);
  CHECK(d[0] == 32 * 40);
}

void test_interpolation() {
  for (int f = 0; f < 4; ++f) {
    int s = 0;
    for (int k = 0; k < 8; ++k) s += kLumaFilter[f][k];
    CHECK(s == 64);
  }
  for (int f = 0; f < 8; ++f) CHECK(kChromaFilter[f][0] + kChromaFilter[f][1] + kChromaFilter[f][2] + kChromaFilter[f][3] == 64);
  Rng rng{99};
  Plane ref;
  ref.alloc(48, 40);
  for (uint8_t& v : ref.px) v = static_cast<uint8_t>(rng.range(0, 255));
  bool exact = true;
  for (int trial = 0; trial < 3000 && exact; ++trial) {
    Mv mv;
    mv.x = static_cast<int16_t>(rng.range(-80, 200));
    mv.y = static_cast<int16_t>(rng.range(-80, 160));
    const int w = rng.range(0, 1) ? 8 : 16, h = rng.range(0, 1) ? 8 : 16;
    int32_t got[256];
    mc_luma(ref, 8, 8, w, h, mv, got);
    // Rational reference: the non-separable double sum, divided by 64 with floor when both
    // fractions are non-zero (the normative intermediate precision), with clamped coordinates.
    const int fx = mv.x & 3, fy = mv.y & 3, ix = 8 + (mv.x >> 2), iy = 8 + (mv.y >> 2);
    for (int y = 0; y < h && exact; ++y)
      for (int x = 0; x < w; ++x) {
        int64_t acc = 0;
        for (int j = 0; j < 8; ++j)
          for (int i = 0; i < 8; ++i) {
            const int wy = fy ? kLumaFilter[fy][j] : (j == 3 ? 64 : 0);
            const int wx = fx ? kLumaFilter[fx][i] : (i == 3 ? 64 : 0);
            acc += static_cast<int64_t>(wy) * wx * ref.clamped(ix + x + i - 3, iy + y + j - 3);
          }
        int64_t want;
        if (fx && fy) want = acc >= 0 ? acc / 64 : -((-acc + 63) / 64);
        else want = acc / 64;
        if (want != got[y * w + x]) exact = false;
      }
  }
  CHECK(exact);
  // A linear ramp is reproduced exactly at every quarter position (all taps sum to 64 and the
  // filters have zero first moment about their phase).
  Plane ramp;
  ramp.alloc(64, 16);
  for (int y = 0; y < 16; ++y)
    for (int x = 0; x < 64; ++x) ramp.row(y)[x] = static_cast<uint8_t>(4 * x);
  for (int f = 0; f < 4; ++f) {
    int32_t t[64];
    uint8_t o[64];
    Mv mv;
    mv.x = static_cast<int16_t>(f);
    mc_luma(ramp, 20, 4, 8, 8, mv, t);
    finish_uni(t, 64, o);
    CHECK(o[0] == 4 * 20 + f);
  }
}

void test_intra() {
  Plane p;
  p.alloc(32, 32, 0);
  for (int y = 0; y < 32; ++y)
    for (int x = 0; x < 32; ++x) p.row(y)[x] = static_cast<uint8_t>(10 + 3 * x + 2 * y);
  IntraAvail av{2, 2, 3, 0, false};  // block at (16, 16) is in the last macroblock
  uint8_t out[256];
  Plane flat;
  flat.alloc(32, 32, 77);
  predict_intra(flat, 16, 16, 8, 0, av, out);  // planar of a constant is that constant
  for (int i = 0; i < 64; ++i) CHECK(out[i] == 77);
  predict_intra(p, 16, 16, 8, 1, av, out);  // DC: mean of the 8 samples above and 8 to the left
  int sum = 8;
  for (int i = 0; i < 8; ++i) sum += p.at(16 + i, 15) + p.at(15, 16 + i);
  CHECK(out[0] == sum / 16 && out[63] == sum / 16);
  predict_intra(p, 16, 16, 4, 2, av, out);  // vertical copies the row above
  for (int x = 0; x < 4; ++x) CHECK(out[12 + x] == p.at(16 + x, 15));
  predict_intra(p, 16, 16, 4, 3, av, out);  // horizontal copies the left column
  for (int y = 0; y < 4; ++y) CHECK(out[y * 4 + 3] == p.at(15, 16 + y));
  predict_intra(p, 16, 16, 4, 6, av, out);  // 45 degrees down-right: corner on the diagonal
  for (int i = 0; i < 4; ++i) CHECK(out[i * 4 + i] == p.at(15, 15));
  IntraAvail none{2, 2, 0, 0, false};
  predict_intra(p, 0, 0, 16, 1, none, out);  // nothing available: 128
  CHECK(out[0] == 128 && out[255] == 128);
}

void test_mv_prediction() {
  std::vector<MbInfo> mbs(9);
  for (MbInfo& m : mbs)
    for (int8_t& v : m.imode) v = -1;
  MbGrid g{mbs.data(), 3, 3};
  auto set = [&](int mbx, int mby, int x, int y) {
    MbInfo& m = g.at(mbx, mby);
    for (int b = 0; b < 4; ++b) {
      m.use[b] = 1;
      m.mv[b][0].x = static_cast<int16_t>(x);
      m.mv[b][0].y = static_cast<int16_t>(y);
    }
  };
  set(0, 1, 4, -8);   // left
  set(1, 0, 12, 0);   // above
  set(2, 0, 7, 20);   // above right
  const PartRect r16 = part_rect(kMbInter16, 0);
  Mv m = g.predict_mv(1, 1, r16, 0);
  CHECK(m.x == 7 && m.y == 0);  // component-wise median
  CHECK(g.predict_mv(1, 1, r16, 1) == Mv{});  // no neighbour uses list 1
  g.at(2, 0).use[2] = 0;  // the above-right block no longer predicts from list 0
  m = g.predict_mv(1, 1, r16, 0);
  CHECK(m.x == 4 && m.y == 0);  // median of (4,-8), (12,0) and (0,0)
  // Bottom 16x8 partition: C is not yet decoded, so D (above-left) replaces it.
  MbInfo& cur = g.at(1, 1);
  for (int b = 0; b < 2; ++b) {
    cur.use[b] = 1;
    cur.mv[b][0].x = 40;
    cur.mv[b][0].y = 40;
  }
  m = g.predict_mv(1, 1, part_rect(kMbInter16x8, 1), 0);
  CHECK(m.x == 4 && m.y == -8);  // median of A (4,-8), B (40,40) and D, the left MB's upper block (4,-8)
  // Most probable mode: minimum of left and above, DC where not intra.
  g.at(0, 1).imode[3] = 7;
  CHECK(g.most_probable_mode(1, 1, 0, 0) == 1);
  g.at(1, 0).imode[12] = 4;
  for (int i = 0; i < 16; ++i) g.at(0, 1).imode[i] = 9;
  CHECK(g.most_probable_mode(1, 1, 0, 0) == 4);
  // Planar (mode 0) neighbours must win the minimum. GCC 15.2 -O2 once compiled the "not intra
  // counts as DC" test as "<= 0", which turned a planar neighbour above into DC.
  g.at(1, 0).imode[12] = 0;
  CHECK(g.most_probable_mode(1, 1, 0, 0) == 0);
  g.at(1, 0).imode[12] = -1;
  for (int i = 0; i < 16; ++i) g.at(0, 1).imode[i] = 0;
  CHECK(g.most_probable_mode(1, 1, 0, 0) == 0);
  for (int i = 0; i < 16; ++i) g.at(1, 1).imode[i] = 5;
  g.at(1, 1).imode[0] = 0;
  CHECK(g.most_probable_mode(1, 1, 0, 1) == 0);  // above, inside the macroblock
  CHECK(g.most_probable_mode(1, 1, 1, 0) == 0);  // left, inside the macroblock
  CHECK(g.most_probable_mode(1, 1, 1, 1) == 5);
}

void test_deblock() {
  // Two intra macroblocks side by side with a step between them: the edge is smoothed at qp 37
  // and left alone at qp 10, where beta is zero.
  for (int qp : {10, 37}) {
    Picture p;
    p.alloc(32, 16);
    for (int y = 0; y < 16; ++y)
      for (int x = 0; x < 32; ++x) p.p[0].row(y)[x] = x < 16 ? 100 : 108;
    MbInfo mbs[2];
    for (MbInfo& m : mbs) {
      m.intra = true;
      m.qp = static_cast<uint8_t>(qp);
      m.t8 = true;
    }
    deblock_picture(p, mbs, 2, 1);
    const int step = p.p[0].at(16, 5) - p.p[0].at(15, 5);
    CHECK(qp == 10 ? step == 8 : step < 8);
    CHECK(p.p[0].at(3, 5) == 100 && p.p[0].at(30, 5) == 108);
  }
  // Inter blocks with equal motion and no coefficients: strength 0, nothing changes.
  Picture p;
  p.alloc(32, 16);
  for (int y = 0; y < 16; ++y)
    for (int x = 0; x < 32; ++x) p.p[0].row(y)[x] = x < 16 ? 100 : 104;
  MbInfo mbs[2];
  for (MbInfo& m : mbs) {
    m.qp = 40;
    m.t8 = true;
    for (int b = 0; b < 4; ++b) m.use[b] = 1;
  }
  deblock_picture(p, mbs, 2, 1);
  CHECK(p.p[0].at(16, 5) - p.p[0].at(15, 5) == 4);
}

void test_gop_and_cuts() {
  std::vector<uint8_t> types;
  std::vector<int> order;
  plan_gop(std::vector<uint8_t>(10, 0), 2, 60, types, order);
  CHECK((order == std::vector<int>{0, 3, 1, 2, 6, 4, 5, 9, 7, 8}));
  CHECK(types[0] == kFrameI && types[3] == kFrameP && types[1] == kFrameB);
  std::vector<uint8_t> cuts(10, 0);
  cuts[5] = 1;
  plan_gop(cuts, 2, 60, types, order);
  CHECK((order == std::vector<int>{0, 3, 1, 2, 4, 5, 8, 6, 7, 9}));
  CHECK(types[4] == kFrameP && types[5] == kFrameI);
  plan_gop(std::vector<uint8_t>(7, 0), 0, 3, types, order);
  CHECK(types[3] == kFrameI && types[6] == kFrameI && types[2] == kFrameP);
  Video v;
  synthesize("cut", 96, 64, 16, v);
  const std::vector<uint8_t> found = detect_scene_cuts(analyse_costs(v.frames));
  int count = 0;
  for (size_t i = 0; i < found.size(); ++i) count += found[i];
  CHECK(found[8] == 1 && count == 1);
  synthesize("pan", 96, 64, 16, v);
  int pan_cuts = 0;
  for (uint8_t c : detect_scene_cuts(analyse_costs(v.frames))) pan_cuts += c;
  CHECK(pan_cuts == 0);
}

void test_round_trips() {
  struct Case {
    const char* seq;
    int w, h, frames;
    EncoderConfig cfg;
  };
  std::vector<Case> cases;
  const std::vector<std::string> names = synth_names();
  for (size_t i = 0; i < names.size(); ++i) {
    EncoderConfig c;
    c.qp = 20 + static_cast<int>(i) * 4;
    c.bframes = static_cast<int>(i % 4);
    c.aq = i % 2 == 1;
    c.deblock = i != 3;
    cases.push_back({names[i].c_str(), i == 2 ? 70 : 64, i == 2 ? 38 : 48, 9, c});
  }
  EncoderConfig crf;
  crf.crf = 30;
  cases.push_back({"orbit", 48, 32, 7, crf});
  EncoderConfig intra;
  intra.keyint = 1;
  intra.qp = 8;
  cases.push_back({"zoom", 32, 32, 3, intra});
  EncoderConfig fast;
  fast.fast = true;
  fast.qp = 45;
  cases.push_back({"grain", 64, 48, 6, fast});
  for (const Case& c : cases) {
    Video v;
    CHECK(synthesize(c.seq, c.w, c.h, c.frames, v));
    const EncodeResult r = encode_sequence(v.frames, 25, 1, c.cfg);
    std::vector<uint32_t> pocs;
    DecodeSummary sum;
    const std::vector<Picture> dec = decode_all(r.stream, &pocs, &sum);
    CHECK(sum.frames_damaged == 0);
    CHECK(dec.size() == v.frames.size());
    CHECK(frames_md5(dec) == frames_md5(r.recon));
    for (size_t i = 0; i < pocs.size(); ++i) CHECK(pocs[i] == i);  // display order restored
    double psnr = 0;
    for (size_t i = 0; i < dec.size() && i < v.frames.size(); ++i) psnr += psnr_plane(v.frames[i].p[0], dec[i].p[0]);
    psnr /= static_cast<double>(v.frames.size());
    std::printf("  %s %dx%d qp %d: %zu bytes, luma PSNR %.2f dB\n", c.seq, c.w, c.h, c.cfg.qp, r.stream.size(), psnr);
    CHECK(psnr > (c.cfg.qp <= 20 ? 38.0 : 22.0));
  }
}

void test_rate_control() {
  Video v;
  synthesize("orbit", 160, 96, 50, v);
  for (int kbps : {100, 250}) {
    EncoderConfig c;
    c.bitrate_kbps = kbps;
    const EncodeResult r = encode_sequence(v.frames, 25, 1, c);
    const double got = static_cast<double>(r.stream.size()) * 8 / 2.0 / 1000;
    std::printf("  bitrate target %d kbps, got %.1f kbps, VBV underflows %d\n", kbps, got, r.vbv_underflows);
    CHECK(got > kbps * 0.85 && got < kbps * 1.15);
    CHECK(r.vbv_underflows == 0);
  }
}

void test_corruption() {
  Video v;
  synthesize("orbit", 64, 48, 8, v);
  EncoderConfig c;
  c.qp = 30;
  const EncodeResult r = encode_sequence(v.frames, 25, 1, c);
  // Truncation at every length: no crash, never more frames than coded.
  size_t total = 0;
  for (size_t len = 0; len <= r.stream.size(); ++len) {
    std::vector<uint8_t> t(r.stream.begin(), r.stream.begin() + static_cast<std::ptrdiff_t>(len));
    const std::vector<Picture> out = decode_all(t);
    CHECK(out.size() <= v.frames.size());
    total += out.size();
  }
  CHECK(total > 0);
  // Random byte damage.
  Rng rng{2024};
  for (int trial = 0; trial < 300; ++trial) {
    std::vector<uint8_t> t = r.stream;
    const int hits = rng.range(1, 8);
    for (int k = 0; k < hits; ++k) {
      const size_t at = static_cast<size_t>(rng.range(0, static_cast<int>(t.size()) - 1));
      t[at] = static_cast<uint8_t>(rng.next());
    }
    decode_all(t);
  }
  // A damaged payload byte must be reported as a changed picture, not silently ignored.
  std::vector<uint8_t> t = r.stream;
  t[t.size() / 2] ^= 0x55;
  CHECK(frames_md5(decode_all(t)) != frames_md5(r.recon));
}

void test_metrics() {
  Plane a, b;
  a.alloc(16, 16, 100);
  b.alloc(16, 16, 101);
  CHECK(std::fabs(psnr_plane(a, b) - 48.1308) < 1e-3);
  CHECK(std::fabs(ssim_luma(a, a) - 1.0) < 1e-12);
  CHECK(md5_hex(reinterpret_cast<const uint8_t*>("abc"), 3) == "900150983cd24fb0d6963f7d28e17f72");
  std::vector<RdPoint> anchor = {{100, 30}, {180, 33}, {320, 36}, {600, 39}};
  std::vector<RdPoint> test = anchor;
  for (RdPoint& p : test) p.kbps *= 0.8;
  double bd = 0;
  CHECK(bd_rate(anchor, test, bd));
  CHECK(std::fabs(bd + 20.0) < 1e-6);
  std::vector<RdPoint> far = {{100, 50}, {200, 60}};
  CHECK(!bd_rate(anchor, far, bd));
}

void test_input_limits() {
  auto y4m = [](const std::string& text) {
    std::vector<uint8_t> d(text.begin(), text.end());
    d.shrink_to_fit();
    return d;
  };
  Video v;
  std::string err;
  // A frame line shorter than "FRAME" at the end of the file: rejected, and (under ASan) without
  // reading past the buffer.
  CHECK(!parse_y4m(y4m("YUV4MPEG2 W16 H16 F25:1 C420\n\n"), v, err));
  CHECK(!parse_y4m(y4m("YUV4MPEG2 W16 H16 F25:1 C420\nFR\n"), v, err));
  // 4096x1040 is within 4096 on each side, but its coded area exceeds 2^22 samples, which the
  // decoder rejects: the encoder must not accept it either.
  CHECK(!parse_y4m(y4m("YUV4MPEG2 W4096 H1040 F25:1 C420\n"), v, err));
  CHECK(parse_y4m(y4m("YUV4MPEG2 W4096 H1024 F25:1 C420\n"), v, err));
  std::vector<Picture> big(1);
  big[0].alloc(4096, 1040);
  CHECK(encode_sequence(big, 25, 1, EncoderConfig{}).stream.empty());
  std::vector<Picture> mixed(2);
  mixed[0].alloc(32, 32);
  mixed[1].alloc(16, 16);
  CHECK(encode_sequence(mixed, 25, 1, EncoderConfig{}).stream.empty());
  // Incremental MD5 in uneven pieces equals the one-shot digest.
  std::vector<uint8_t> bytes(1000);
  for (size_t i = 0; i < bytes.size(); ++i) bytes[i] = static_cast<uint8_t>(i * 7 + 3);
  Md5 m;
  for (size_t at = 0, step = 1; at < bytes.size(); at += step, step = step * 2 + 1)
    m.add(bytes.data() + at, std::min(step, bytes.size() - at));
  CHECK(m.hex() == md5_hex(bytes.data(), bytes.size()));
}

void test_conformance() {
  std::vector<uint8_t> manifest;
  if (!read_file(g_root + "/conformance/manifest.txt", manifest)) {
    std::printf("  FAIL cannot read conformance/manifest.txt under %s\n", g_root.c_str());
    ++g_failures;
    return;
  }
  std::istringstream in(std::string(manifest.begin(), manifest.end()));
  std::string line;
  int n = 0;
  while (std::getline(in, line)) {
    if (line.empty() || line[0] == '#') continue;
    // file seq width height frames qp bframes keyint flags stream-md5 decoded-md5
    std::istringstream ls(line);
    std::string file, seq, flags, smd5, dmd5;
    int w, h, frames, qp, bf, ki;
    ls >> file >> seq >> w >> h >> frames >> qp >> bf >> ki >> flags >> smd5 >> dmd5;
    std::vector<uint8_t> stream;
    CHECK(read_file(g_root + "/conformance/" + file, stream));
    CHECK(md5_hex(stream.data(), stream.size()) == smd5);
    CHECK(frames_md5(decode_all(stream)) == dmd5);
    // The encoder reproduces the same bytes on this platform and compiler.
    Video v;
    CHECK(synthesize(seq, w, h, frames, v));
    EncoderConfig c;
    c.qp = qp;
    c.bframes = bf;
    c.keyint = ki;
    c.aq = flags.find("aq") != std::string::npos;
    c.deblock = flags.find("nodeblock") == std::string::npos;
    if (flags.find("crf") != std::string::npos) c.crf = qp;
    if (flags.find("abr") != std::string::npos) c.bitrate_kbps = qp * 10;
    const EncodeResult r = encode_sequence(v.frames, 25, 1, c);
    CHECK(md5_hex(r.stream.data(), r.stream.size()) == smd5);
    ++n;
  }
  CHECK(n >= 6);
}

}  // namespace

int main(int argc, char** argv) {
  if (argc > 1) g_root = argv[1];
  const std::string only = argc > 2 ? argv[2] : "";
  const std::pair<const char*, std::function<void()>> tests[] = {
      {"range_coder", test_range_coder}, {"transforms", test_transforms},   {"interpolation", test_interpolation},
      {"intra", test_intra},             {"mv_prediction", test_mv_prediction}, {"deblock", test_deblock},
      {"gop_and_cuts", test_gop_and_cuts}, {"metrics", test_metrics},       {"round_trips", test_round_trips},
      {"corruption", test_corruption},   {"rate_control", test_rate_control}, {"input_limits", test_input_limits},
      {"conformance", test_conformance}};
  for (const auto& t : tests) {
    if (!only.empty() && only != t.first) continue;
    const int before = g_failures;
    std::printf("%s\n", t.first);
    t.second();
    std::printf("  %s\n", g_failures == before ? "ok" : "FAILED");
  }
  std::printf(g_failures ? "%d check(s) failed\n" : "all tests passed\n", g_failures);
  return g_failures ? 1 : 0;
}
