// Rate-distortion and speed measurements over the synthetic sequences.
// Usage: ks_bench [out-dir] [width height frames]  -> writes rd.csv and rd.svg, prints tables.
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

#include "src/decoder.hpp"
#include "src/encoder.hpp"
#include "src/media.hpp"

using namespace ks;

namespace {

struct Config {
  const char* name;
  int bframes, keyint;
};
const Config kConfigs[] = {{"intra-only", 0, 1}, {"P-only", 0, 60}, {"IBBP", 2, 60}};
const int kQps[] = {22, 27, 32, 37};

struct Point {
  double kbps, psnr, ssim_db, enc_fps, dec_fps;
};

double ssim_db(double s) { return -10.0 * std::log10(1.0 - (s < 0.999999 ? s : 0.999999)); }

std::string svg(const std::vector<std::string>& seqs, const std::vector<std::vector<std::vector<Point>>>& rd) {
  const int pw = 300, ph = 210, cols = 3, ox = 54, oy = 40;
  const int W = cols * pw + 20, H = 2 * ph + 70;
  const char* colors[] = {"#9a8f7a", "#c0703a", "#2f5f73"};
  std::string s;
  char b[512];
  std::snprintf(b, sizeof b,
                "<svg xmlns=\"http://www.w3.org/2000/svg\" viewBox=\"0 0 %d %d\" width=\"%d\" height=\"%d\" "
                "font-family=\"Georgia, serif\" font-size=\"11\">\n<rect width=\"100%%\" height=\"100%%\" fill=\"#f6f1e6\"/>\n",
                W, H, W, H);
  s += b;
  for (int c = 0; c < 3; ++c) {
    std::snprintf(b, sizeof b,
                  "<rect x=\"%d\" y=\"12\" width=\"14\" height=\"4\" fill=\"%s\"/><text x=\"%d\" y=\"18\" fill=\"#2b2620\">%s</text>\n",
                  20 + c * 130, colors[c], 40 + c * 130, kConfigs[c].name);
    s += b;
  }
  s += "<text x=\"420\" y=\"18\" fill=\"#2b2620\">luma PSNR (dB) against bitrate (kbit/s)</text>\n";
  for (size_t q = 0; q < seqs.size(); ++q) {
    const int px = static_cast<int>(q % cols) * pw + 10, py = static_cast<int>(q / cols) * ph + 30;
    double xmin = 1e9, xmax = 0, ymin = 1e9, ymax = 0;
    for (const auto& curve : rd[q])
      for (const Point& p : curve) {
        xmin = std::fmin(xmin, std::log(p.kbps));
        xmax = std::fmax(xmax, std::log(p.kbps));
        ymin = std::fmin(ymin, p.psnr);
        ymax = std::fmax(ymax, p.psnr);
      }
    ymin = std::floor(ymin) - 0.5;
    ymax = std::ceil(ymax) + 0.5;
    const double gw = pw - ox - 14, gh = ph - oy - 20;
    auto X = [&](double kbps) { return px + ox + (std::log(kbps) - xmin) / (xmax - xmin + 1e-9) * gw; };
    auto Y = [&](double db) { return py + 10 + (ymax - db) / (ymax - ymin) * gh; };
    std::snprintf(b, sizeof b,
                  "<rect x=\"%d\" y=\"%d\" width=\"%.0f\" height=\"%.0f\" fill=\"none\" stroke=\"#8a8070\"/>\n"
                  "<text x=\"%d\" y=\"%d\" fill=\"#2b2620\" font-weight=\"bold\">%s</text>\n",
                  px + ox, py + 10, gw, gh, px + ox, py + 4, seqs[q].c_str());
    s += b;
    for (int t = static_cast<int>(std::ceil(ymin)); t <= static_cast<int>(ymax); t += 2) {
      std::snprintf(b, sizeof b, "<text x=\"%d\" y=\"%.1f\" text-anchor=\"end\" fill=\"#5a5246\">%d</text>\n", px + ox - 4,
                    Y(t) + 4, t);
      s += b;
    }
    const double kmin = std::exp(xmin), kmax = std::exp(xmax);
    for (double k : {kmin, std::sqrt(kmin * kmax), kmax}) {
      std::snprintf(b, sizeof b, "<text x=\"%.1f\" y=\"%.1f\" text-anchor=\"middle\" fill=\"#5a5246\">%.0f</text>\n", X(k),
                    py + 10 + gh + 14, k);
      s += b;
    }
    for (int c = 0; c < 3; ++c) {
      s += "<polyline fill=\"none\" stroke-width=\"2\" stroke=\"";
      s += colors[c];
      s += "\" points=\"";
      for (const Point& p : rd[q][static_cast<size_t>(c)]) {
        std::snprintf(b, sizeof b, "%.1f,%.1f ", X(p.kbps), Y(p.psnr));
        s += b;
      }
      s += "\"/>\n";
      for (const Point& p : rd[q][static_cast<size_t>(c)]) {
        std::snprintf(b, sizeof b, "<circle cx=\"%.1f\" cy=\"%.1f\" r=\"2.5\" fill=\"%s\"/>\n", X(p.kbps), Y(p.psnr),
                      colors[c]);
        s += b;
      }
    }
  }
  s += "</svg>\n";
  return s;
}

}  // namespace

int main(int argc, char** argv) {
  const std::string out = argc > 1 ? argv[1] : ".";
  const int w = argc > 3 ? std::atoi(argv[2]) : 320, h = argc > 3 ? std::atoi(argv[3]) : 192;
  const int frames = argc > 4 ? std::atoi(argv[4]) : 30;
  const std::vector<std::string> seqs = synth_names();
  std::vector<std::vector<std::vector<Point>>> rd(seqs.size());
  std::string csv = "sequence,config,qp,kbps,psnr_y,ssim_y,ssim_db,encode_fps,decode_fps\n";
  for (size_t q = 0; q < seqs.size(); ++q) {
    Video v;
    synthesize(seqs[q], w, h, frames, v);
    const double secs = static_cast<double>(frames) / 25.0;
    rd[q].resize(3);
    for (int c = 0; c < 3; ++c)
      for (int qp : kQps) {
        EncoderConfig cfg;
        cfg.qp = qp;
        cfg.bframes = kConfigs[c].bframes;
        cfg.keyint = kConfigs[c].keyint;
        const auto t0 = std::chrono::steady_clock::now();
        const EncodeResult r = encode_sequence(v.frames, 25, 1, cfg);
        const auto t1 = std::chrono::steady_clock::now();
        std::vector<Picture> dec;
        decode_stream(r.stream.data(), r.stream.size(), [&](const Picture& p, const FrameInfo&) { dec.push_back(p); });
        const auto t2 = std::chrono::steady_clock::now();
        if (frames_md5(dec) != frames_md5(r.recon)) {
          std::fprintf(stderr, "decoder mismatch on %s\n", seqs[q].c_str());
          return 1;
        }
        double psnr = 0, ssim = 0;
        for (size_t i = 0; i < dec.size(); ++i) {
          psnr += psnr_plane(v.frames[i].p[0], dec[i].p[0]);
          ssim += ssim_luma(v.frames[i].p[0], dec[i].p[0]);
        }
        psnr /= frames;
        ssim /= frames;
        const double es = std::chrono::duration<double>(t1 - t0).count();
        const double ds = std::chrono::duration<double>(t2 - t1).count();
        const Point p{static_cast<double>(r.stream.size()) * 8 / secs / 1000, psnr, ssim_db(ssim), frames / es,
                      frames / ds};
        rd[q][static_cast<size_t>(c)].push_back(p);
        char line[256];
        std::snprintf(line, sizeof line, "%s,%s,%d,%.2f,%.3f,%.5f,%.3f,%.1f,%.1f\n", seqs[q].c_str(), kConfigs[c].name,
                      qp, p.kbps, p.psnr, ssim, p.ssim_db, p.enc_fps, p.dec_fps);
        csv += line;
        std::fputs(line, stdout);
        std::fflush(stdout);
      }
  }
  write_file(out + "/rd.csv", std::vector<uint8_t>(csv.begin(), csv.end()));
  const std::string chart = svg(seqs, rd);
  write_file(out + "/rd.svg", std::vector<uint8_t>(chart.begin(), chart.end()));
  std::printf("\n| Sequence | P-only vs intra-only (PSNR) | IBBP vs P-only (PSNR) | IBBP vs P-only (SSIM) | IBBP vs intra-only (PSNR) |\n");
  std::printf("| --- | ---: | ---: | ---: | ---: |\n");
  double sum[4] = {0, 0, 0, 0};
  int n[4] = {0, 0, 0, 0};
  for (size_t q = 0; q < seqs.size(); ++q) {
    auto pts = [&](int c, bool use_ssim) {
      std::vector<RdPoint> v;
      for (const Point& p : rd[q][static_cast<size_t>(c)]) v.push_back({p.kbps, use_ssim ? p.ssim_db : p.psnr});
      return v;
    };
    const int pairs[4][3] = {{1, 0, 0}, {2, 1, 0}, {2, 1, 1}, {2, 0, 0}};
    std::printf("| %s |", seqs[q].c_str());
    for (int k = 0; k < 4; ++k) {
      double bd = 0;
      if (bd_rate(pts(pairs[k][1], pairs[k][2]), pts(pairs[k][0], pairs[k][2]), bd)) {
        std::printf(" %+.1f%% |", bd);
        sum[k] += bd;
        ++n[k];
      } else {
        std::printf(" no overlap |");
      }
    }
    std::printf("\n");
  }
  std::printf("| mean |");
  for (int k = 0; k < 4; ++k) std::printf(" %+.1f%% |", n[k] ? sum[k] / n[k] : 0.0);
  std::printf("\n");
  return 0;
}
