// Deterministic synthetic test sequences in integer arithmetic: the same bytes on every platform.
#include <cstdint>
#include <string>
#include <utility>
#include <vector>

#include "media.hpp"

namespace ks {

namespace {

uint32_t hash3(int x, int y, uint32_t seed) {
  uint32_t h = static_cast<uint32_t>(x) * 0x8da6b343u ^ static_cast<uint32_t>(y) * 0xd8163841u ^ seed * 0xcb1ab31fu;
  h ^= h >> 15;
  h *= 0x2c1b3c6du;
  h ^= h >> 12;
  h *= 0x297a2d39u;
  h ^= h >> 15;
  return h;
}

// Value noise at (x, y) given in 1/256 pixel, cell size 2^lg pixels, result 0..255.
int value_noise(int64_t x, int64_t y, int lg, uint32_t seed) {
  const int sh = 8 + lg;
  const int64_t cx = x >> sh, cy = y >> sh;
  const int fx = static_cast<int>((x >> (sh - 8)) & 255), fy = static_cast<int>((y >> (sh - 8)) & 255);
  auto v = [&](int64_t i, int64_t j) { return static_cast<int>(hash3(static_cast<int>(i), static_cast<int>(j), seed) & 255); };
  const int top = v(cx, cy) * (256 - fx) + v(cx + 1, cy) * fx;
  const int bot = v(cx, cy + 1) * (256 - fx) + v(cx + 1, cy + 1) * fx;
  return (top * (256 - fy) + bot * fy) >> 16;
}

// A textured surface with soft blobs, fine detail and some hard edges (stripes and a checker).
void texture(int64_t x, int64_t y, uint32_t seed, int& Y, int& U, int& V) {
  int v = (value_noise(x, y, 5, seed) * 2 + value_noise(x, y, 3, seed + 7) + value_noise(x, y, 1, seed + 13)) / 4;
  const int64_t px = x >> 8, py = y >> 8;
  if ((((px >> 4) ^ (py >> 4)) & 1) && (seed & 1)) v = (v * 3 + 255) / 4;
  if (((px + py * 2) / 9) % 5 == 0) v = v / 2;
  Y = 16 + (v * 219) / 255;
  U = 128 + (value_noise(x, y, 6, seed + 31) - 128) / 2;
  V = 128 + (value_noise(x, y, 6, seed + 57) - 128) / 2;
}

struct Rng {
  uint64_t s;
  uint32_t next() {
    s += 0x9e3779b97f4a7c15ull;
    uint64_t z = s;
    z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9ull;
    z = (z ^ (z >> 27)) * 0x94d049bb133111ebull;
    return static_cast<uint32_t>((z ^ (z >> 31)) >> 32);
  }
};

void put(Picture& p, int x, int y, int Yv, int Uv, int Vv) {
  p.p[0].row(y)[x] = clip8(Yv);
  if (!(x & 1) && !(y & 1)) {
    p.p[1].row(y / 2)[x / 2] = clip8(Uv);
    p.p[2].row(y / 2)[x / 2] = clip8(Vv);
  }
}

// Scene with a background seen through a camera offset and objects on top. Positions in 1/256 px.
void scene(Picture& p, int f, uint32_t seed, int64_t camx, int64_t camy, bool objects) {
  const int w = p.width(), h = p.height();
  for (int y = 0; y < h; ++y)
    for (int x = 0; x < w; ++x) {
      int Y, U, V;
      texture(camx + x * 256, camy + y * 256, seed, Y, U, V);
      if (objects) {
        // A disc moving right and down, a square moving left, a bar moving up, at sub-pixel speeds.
        const int64_t dx0 = static_cast<int64_t>(x) * 256 - (w * 256 / 5 + f * 384);
        const int64_t dy0 = static_cast<int64_t>(y) * 256 - (h * 256 / 3 + f * 160);
        const int64_t r = static_cast<int64_t>(h) * 256 / 5;
        if (dx0 * dx0 + dy0 * dy0 < r * r) texture(dx0 + 100000, dy0 + 100000, seed + 101, Y, U, V);
        const int64_t sx = static_cast<int64_t>(x) * 256 - (w * 256 * 3 / 4 - f * 448);
        const int64_t sy = static_cast<int64_t>(y) * 256 - (h * 256 / 2);
        if (sx >= 0 && sx < h * 256 / 4 && sy >= 0 && sy < h * 256 / 4) texture(sx + 50000, sy, seed + 202, Y, U, V);
        const int64_t by = static_cast<int64_t>(y) * 256 - (h * 256 * 3 / 4 - f * 200);
        if (x > w / 2 && x < w / 2 + w / 12 && by >= 0 && by < h * 256 / 6) {
          Y = 200 - (x - w / 2) * 4;
          U = 90;
          V = 170;
        }
      }
      put(p, x, y, Y, U, V);
    }
}

}  // namespace

std::vector<std::string> synth_names() { return {"orbit", "pan", "zoom", "grain", "cut", "fade"}; }

bool synthesize(const std::string& name, int w, int h, int frames, Video& out) {
  if (w < 16 || h < 16 || (w & 1) || (h & 1) || frames < 1) return false;
  out.fps_num = 25;
  out.fps_den = 1;
  out.frames.clear();
  for (int f = 0; f < frames; ++f) {
    Picture p;
    p.alloc(w, h);
    if (name == "orbit") {
      scene(p, f, 11, 0, 0, true);
    } else if (name == "pan") {
      scene(p, 0, 23, static_cast<int64_t>(f) * 320, static_cast<int64_t>(f) * 96, false);
    } else if (name == "zoom") {
      // Scale grows by 1/64 per frame around the centre.
      const int64_t s = 256 + f * 4;
      for (int y = 0; y < h; ++y)
        for (int x = 0; x < w; ++x) {
          int Y, U, V;
          const int64_t tx = (static_cast<int64_t>(x - w / 2) * 65536) / s + w * 128;
          const int64_t ty = (static_cast<int64_t>(y - h / 2) * 65536) / s + h * 128;
          texture(tx, ty, 37, Y, U, V);
          put(p, x, y, Y, U, V);
        }
    } else if (name == "grain") {
      scene(p, f / 4, 41, static_cast<int64_t>(f) * 64, 0, false);
      Rng rng{static_cast<uint64_t>(f) * 7919u + 1};
      for (int y = 0; y < h; ++y)
        for (int x = 0; x < w; ++x) {
          const uint32_t r = rng.next();
          const int n = static_cast<int>(r & 15) + static_cast<int>((r >> 4) & 15) - 15;
          p.p[0].row(y)[x] = clip8(p.p[0].row(y)[x] + n);
        }
    } else if (name == "cut") {
      if (f < frames / 2)
        scene(p, f, 53, static_cast<int64_t>(f) * 200, 0, true);
      else
        scene(p, f, 68, 0, static_cast<int64_t>(f) * 150, false);
    } else if (name == "fade") {
      // Fade the first scene to black over the middle third, then fade the second scene in.
      const int third = frames / 3 > 0 ? frames / 3 : 1;
      int level;
      if (f < third)
        level = 256;
      else if (f < 2 * third)
        level = 256 - (f - third) * 256 / third;
      else
        level = (f - 2 * third) * 256 / (frames - 2 * third);
      const bool second = f >= 2 * third;
      scene(p, f, second ? 79 : 83, static_cast<int64_t>(f) * 128, 0, !second);
      for (int c = 0; c < 3; ++c)
        for (uint8_t& v : p.p[c].px) {
          const int base = c == 0 ? 16 : 128;
          v = clip8(base + ((v - base) * level) / 256);
        }
    } else {
      return false;
    }
    out.frames.push_back(std::move(p));
  }
  return true;
}

}  // namespace ks
