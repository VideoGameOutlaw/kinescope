// Around the codec: Y4M input and output, MD5, quality metrics, Bjontegaard rate difference and
// the synthetic test sequences. None of this affects the bitstream.
#pragma once
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "common.hpp"

namespace ks {

struct Video {
  int fps_num = 25, fps_den = 1;
  std::vector<Picture> frames;
};

// Y4M with 8-bit 4:2:0 only (C420, C420jpeg, C420mpeg2, C420paldv or no C tag).
bool parse_y4m(const std::vector<uint8_t>& data, Video& v, std::string& error);
std::vector<uint8_t> serialize_y4m(const Video& v);
bool read_file(const std::string& path, std::vector<uint8_t>& out);
bool write_file(const std::string& path, const std::vector<uint8_t>& data);

// Incremental MD5. hex() pads and finishes: call it once.
class Md5 {
 public:
  void add(const uint8_t* d, size_t n);
  std::string hex();

 private:
  void block();
  uint32_t h_[4] = {0x67452301, 0xefcdab89, 0x98badcfe, 0x10325476};
  uint8_t buf_[64] = {};
  size_t fill_ = 0;
  uint64_t len_ = 0;
};

std::string md5_hex(const uint8_t* data, size_t size);
// MD5 of the raw planes of all frames (Y, U, V per frame, no headers).
std::string frames_md5(const std::vector<Picture>& frames);

double psnr_plane(const Plane& a, const Plane& b);
// Luma SSIM over 8x8 windows on a 4-sample grid.
double ssim_luma(const Plane& a, const Plane& b);

struct RdPoint {
  double kbps;
  double quality;  // PSNR in dB, or SSIM in dB
};
// Bjontegaard rate difference of test against anchor in percent, with monotone piecewise cubic
// (Fritsch-Carlson) interpolation of log rate over quality. Returns false without overlap.
bool bd_rate(std::vector<RdPoint> anchor, std::vector<RdPoint> test, double& percent);

// Deterministic synthetic sequences: orbit, pan, zoom, grain, cut, fade.
std::vector<std::string> synth_names();
bool synthesize(const std::string& name, int width, int height, int frames, Video& out);

}  // namespace ks
