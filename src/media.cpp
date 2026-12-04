#include "media.hpp"

#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <utility>
#include <vector>

namespace ks {

namespace {
bool parse_int(const std::string& s, int& v) {
  if (s.empty() || s.size() > 9) return false;
  v = 0;
  for (char c : s) {
    if (c < '0' || c > '9') return false;
    v = v * 10 + (c - '0');
  }
  return true;
}
}  // namespace

bool parse_y4m(const std::vector<uint8_t>& data, Video& v, std::string& error) {
  size_t pos = 0;
  auto line_end = [&](size_t from) {
    size_t e = from;
    while (e < data.size() && data[e] != '\n') ++e;
    return e;
  };
  size_t e = line_end(0);
  if (e >= data.size()) return error = "no Y4M header line", false;
  const std::string header(data.begin(), data.begin() + static_cast<std::ptrdiff_t>(e));
  if (header.rfind("YUV4MPEG2", 0) != 0) return error = "not a YUV4MPEG2 file", false;
  int w = 0, h = 0;
  v.fps_num = 25;
  v.fps_den = 1;
  size_t i = 9;
  while (i < header.size()) {
    while (i < header.size() && header[i] == ' ') ++i;
    size_t j = i;
    while (j < header.size() && header[j] != ' ') ++j;
    const std::string tok = header.substr(i, j - i);
    i = j;
    if (tok.empty()) continue;
    const std::string val = tok.substr(1);
    switch (tok[0]) {
      case 'W':
        if (!parse_int(val, w)) return error = "bad width", false;
        break;
      case 'H':
        if (!parse_int(val, h)) return error = "bad height", false;
        break;
      case 'F': {
        const size_t c = val.find(':');
        if (c == std::string::npos || !parse_int(val.substr(0, c), v.fps_num) ||
            !parse_int(val.substr(c + 1), v.fps_den) || v.fps_num == 0 || v.fps_den == 0)
          return error = "bad frame rate", false;
        break;
      }
      case 'C':
        if (val != "420" && val != "420jpeg" && val != "420mpeg2" && val != "420paldv")
          return error = "only 8-bit 4:2:0 is supported (C" + val + ")", false;
        break;
      case 'I':
        if (val != "p" && val != "?") return error = "interlaced input is not supported", false;
        break;
      default:
        break;
    }
  }
  if (w < 2 || h < 2 || (w & 1) || (h & 1) || w > 4096 || h > 4096)
    return error = "width and height must be even and at most 4096", false;
  // The bitstream also limits the coded area (both sides rounded up to 16) to 2^22 samples.
  if (static_cast<int64_t>((w + 15) & ~15) * ((h + 15) & ~15) > (int64_t{1} << 22))
    return error = "the picture is too large: the coded area must be at most 4194304 samples", false;
  while (v.fps_num > 65535 || v.fps_den > 65535) {
    v.fps_num = (v.fps_num + 1) / 2;
    v.fps_den = (v.fps_den + 1) / 2;
  }
  pos = e + 1;
  const size_t fsize = static_cast<size_t>(w) * static_cast<size_t>(h) * 3 / 2;
  while (pos < data.size()) {
    e = line_end(pos);
    if (e >= data.size() || e - pos < 5 || std::memcmp(data.data() + pos, "FRAME", 5) != 0)
      return error = "bad FRAME marker", false;
    pos = e + 1;
    if (data.size() - pos < fsize) return error = "truncated frame", false;
    Picture p;
    p.alloc(w, h);
    for (int c = 0; c < 3; ++c) {
      std::memcpy(p.p[c].px.data(), data.data() + pos, p.p[c].px.size());
      pos += p.p[c].px.size();
    }
    v.frames.push_back(std::move(p));
  }
  return true;
}

std::vector<uint8_t> serialize_y4m(const Video& v) {
  std::vector<uint8_t> out;
  if (v.frames.empty()) return out;
  char head[128];
  std::snprintf(head, sizeof head, "YUV4MPEG2 W%d H%d F%d:%d Ip A1:1 C420jpeg\n", v.frames[0].width(),
                v.frames[0].height(), v.fps_num, v.fps_den);
  out.insert(out.end(), head, head + std::strlen(head));
  for (const Picture& p : v.frames) {
    const char* f = "FRAME\n";
    out.insert(out.end(), f, f + 6);
    for (int c = 0; c < 3; ++c) out.insert(out.end(), p.p[c].px.begin(), p.p[c].px.end());
  }
  return out;
}

bool read_file(const std::string& path, std::vector<uint8_t>& out) {
  FILE* f = std::fopen(path.c_str(), "rb");
  if (!f) return false;
  out.clear();
  uint8_t buf[65536];
  size_t n;
  while ((n = std::fread(buf, 1, sizeof buf, f)) > 0) out.insert(out.end(), buf, buf + n);
  std::fclose(f);
  return true;
}

bool write_file(const std::string& path, const std::vector<uint8_t>& data) {
  FILE* f = std::fopen(path.c_str(), "wb");
  if (!f) return false;
  const bool ok = std::fwrite(data.data(), 1, data.size(), f) == data.size();
  return std::fclose(f) == 0 && ok;
}

namespace {
const uint32_t kMd5K[64] = {
    0xd76aa478, 0xe8c7b756, 0x242070db, 0xc1bdceee, 0xf57c0faf, 0x4787c62a, 0xa8304613, 0xfd469501,
    0x698098d8, 0x8b44f7af, 0xffff5bb1, 0x895cd7be, 0x6b901122, 0xfd987193, 0xa679438e, 0x49b40821,
    0xf61e2562, 0xc040b340, 0x265e5a51, 0xe9b6c7aa, 0xd62f105d, 0x02441453, 0xd8a1e681, 0xe7d3fbc8,
    0x21e1cde6, 0xc33707d6, 0xf4d50d87, 0x455a14ed, 0xa9e3e905, 0xfcefa3f8, 0x676f02d9, 0x8d2a4c8a,
    0xfffa3942, 0x8771f681, 0x6d9d6122, 0xfde5380c, 0xa4beea44, 0x4bdecfa9, 0xf6bb4b60, 0xbebfbc70,
    0x289b7ec6, 0xeaa127fa, 0xd4ef3085, 0x04881d05, 0xd9d4d039, 0xe6db99e5, 0x1fa27cf8, 0xc4ac5665,
    0xf4292244, 0x432aff97, 0xab9423a7, 0xfc93a039, 0x655b59c3, 0x8f0ccc92, 0xffeff47d, 0x85845dd1,
    0x6fa87e4f, 0xfe2ce6e0, 0xa3014314, 0x4e0811a1, 0xf7537e82, 0xbd3af235, 0x2ad7d2bb, 0xeb86d391};
const int kMd5R[16] = {7, 12, 17, 22, 5, 9, 14, 20, 4, 11, 16, 23, 6, 10, 15, 21};

uint32_t rotl(uint32_t x, int c) { return (x << c) | (x >> (32 - c)); }
}  // namespace

void Md5::add(const uint8_t* d, size_t n) {
  for (size_t i = 0; i < n; ++i) {
    buf_[fill_++] = d[i];
    if (fill_ == 64) {
      block();
      fill_ = 0;
    }
  }
  len_ += n;
}

std::string Md5::hex() {
  const uint64_t bits = len_ * 8;
  const uint8_t pad = 0x80;
  add(&pad, 1);
  const uint8_t zero = 0;
  while (fill_ != 56) add(&zero, 1);
  uint8_t l[8];
  for (int i = 0; i < 8; ++i) l[i] = static_cast<uint8_t>(bits >> (8 * i));
  add(l, 8);
  static const char* digits = "0123456789abcdef";
  std::string s;
  for (uint32_t v : h_)
    for (int i = 0; i < 4; ++i) {
      const uint8_t b = static_cast<uint8_t>(v >> (8 * i));
      s += digits[b >> 4];
      s += digits[b & 15];
    }
  return s;
}

void Md5::block() {
  uint32_t m[16];
  for (int i = 0; i < 16; ++i)
    m[i] = static_cast<uint32_t>(buf_[i * 4]) | (static_cast<uint32_t>(buf_[i * 4 + 1]) << 8) |
           (static_cast<uint32_t>(buf_[i * 4 + 2]) << 16) | (static_cast<uint32_t>(buf_[i * 4 + 3]) << 24);
  uint32_t a = h_[0], b = h_[1], c = h_[2], d = h_[3];
  for (int i = 0; i < 64; ++i) {
    uint32_t f;
    int g;
    if (i < 16) {
      f = (b & c) | (~b & d);
      g = i;
    } else if (i < 32) {
      f = (d & b) | (~d & c);
      g = (5 * i + 1) & 15;
    } else if (i < 48) {
      f = b ^ c ^ d;
      g = (3 * i + 5) & 15;
    } else {
      f = c ^ (b | ~d);
      g = (7 * i) & 15;
    }
    const uint32_t t = d;
    d = c;
    c = b;
    b = b + rotl(a + f + kMd5K[i] + m[g], kMd5R[(i >> 4) * 4 + (i & 3)]);
    a = t;
  }
  h_[0] += a;
  h_[1] += b;
  h_[2] += c;
  h_[3] += d;
}


std::string md5_hex(const uint8_t* data, size_t size) {
  Md5 m;
  m.add(data, size);
  return m.hex();
}

std::string frames_md5(const std::vector<Picture>& frames) {
  Md5 m;
  for (const Picture& p : frames)
    for (int c = 0; c < 3; ++c) m.add(p.p[c].px.data(), p.p[c].px.size());
  return m.hex();
}

}  // namespace ks
