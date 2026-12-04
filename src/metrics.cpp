// Quality metrics and the Bjontegaard rate difference (measurement only, not part of the codec).
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <utility>
#include <vector>

#include "media.hpp"

namespace ks {

double psnr_plane(const Plane& a, const Plane& b) {
  uint64_t sse = 0;
  for (size_t i = 0; i < a.px.size() && i < b.px.size(); ++i) {
    const int d = a.px[i] - b.px[i];
    sse += static_cast<uint64_t>(d * d);
  }
  if (sse == 0) return 100.0;
  const double mse = static_cast<double>(sse) / static_cast<double>(a.px.size());
  return 10.0 * std::log10(255.0 * 255.0 / mse);
}

double ssim_luma(const Plane& a, const Plane& b) {
  const double c1 = (0.01 * 255) * (0.01 * 255), c2 = (0.03 * 255) * (0.03 * 255);
  double total = 0;
  int count = 0;
  for (int y = 0; y + 8 <= a.h; y += 4)
    for (int x = 0; x + 8 <= a.w; x += 4) {
      double sa = 0, sb = 0, saa = 0, sbb = 0, sab = 0;
      for (int j = 0; j < 8; ++j)
        for (int i = 0; i < 8; ++i) {
          const double va = a.at(x + i, y + j), vb = b.at(x + i, y + j);
          sa += va;
          sb += vb;
          saa += va * va;
          sbb += vb * vb;
          sab += va * vb;
        }
      const double n = 64.0, ma = sa / n, mb = sb / n;
      const double va = saa / n - ma * ma, vb = sbb / n - mb * mb, cov = sab / n - ma * mb;
      total += ((2 * ma * mb + c1) * (2 * cov + c2)) / ((ma * ma + mb * mb + c1) * (va + vb + c2));
      ++count;
    }
  return count ? total / count : 1.0;
}

namespace {
struct Pchip {
  std::vector<double> x, y, m;
  bool build(std::vector<RdPoint> pts) {
    std::sort(pts.begin(), pts.end(), [](const RdPoint& p, const RdPoint& q) { return p.quality < q.quality; });
    for (const RdPoint& p : pts) {
      if (p.kbps <= 0) return false;
      if (!x.empty() && p.quality <= x.back()) continue;
      x.push_back(p.quality);
      y.push_back(std::log(p.kbps));
    }
    const size_t n = x.size();
    if (n < 2) return false;
    std::vector<double> d(n - 1);
    for (size_t k = 0; k + 1 < n; ++k) d[k] = (y[k + 1] - y[k]) / (x[k + 1] - x[k]);
    m.assign(n, 0.0);
    m[0] = d[0];
    m[n - 1] = d[n - 2];
    for (size_t k = 1; k + 1 < n; ++k) {
      if (d[k - 1] * d[k] <= 0) continue;
      const double h0 = x[k] - x[k - 1], h1 = x[k + 1] - x[k];
      const double w1 = 2 * h1 + h0, w2 = h1 + 2 * h0;
      m[k] = (w1 + w2) / (w1 / d[k - 1] + w2 / d[k]);
    }
    return true;
  }
  double eval(double t) const {
    size_t k = 0;
    while (k + 2 < x.size() && t > x[k + 1]) ++k;
    const double h = x[k + 1] - x[k], s = (t - x[k]) / h;
    const double h00 = (1 + 2 * s) * (1 - s) * (1 - s), h10 = s * (1 - s) * (1 - s);
    const double h01 = s * s * (3 - 2 * s), h11 = s * s * (s - 1);
    return h00 * y[k] + h10 * h * m[k] + h01 * y[k + 1] + h11 * h * m[k + 1];
  }
};
}  // namespace

bool bd_rate(std::vector<RdPoint> anchor, std::vector<RdPoint> test, double& percent) {
  Pchip a, t;
  if (!a.build(std::move(anchor)) || !t.build(std::move(test))) return false;
  const double lo = std::max(a.x.front(), t.x.front()), hi = std::min(a.x.back(), t.x.back());
  if (hi <= lo) return false;
  // Simpson's rule on 1000 intervals; the interpolants are smooth cubics between knots.
  const int steps = 1000;
  double ia = 0, it = 0;
  for (int i = 0; i <= steps; ++i) {
    const double q = lo + (hi - lo) * i / steps;
    const double w = (i == 0 || i == steps) ? 1 : (i % 2 ? 4 : 2);
    ia += w * a.eval(q);
    it += w * t.eval(q);
  }
  const double avg = (it - ia) / (3.0 * steps);
  percent = (std::exp(avg) - 1.0) * 100.0;
  return true;
}

}  // namespace ks
