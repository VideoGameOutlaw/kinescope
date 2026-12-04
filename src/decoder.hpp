// The decoder, written from docs/BITSTREAM.md. It never trusts the input: every length, index and
// value read from the stream is checked or clamped, and memory is bounded by the header limits.
#pragma once
#include <cstddef>
#include <cstdint>
#include <functional>
#include <vector>

#include "common.hpp"
#include "syntax.hpp"

namespace ks {

struct FrameInfo {
  FrameType type = kFrameI;
  uint32_t poc = 0;
  int qp = 0;
  size_t bytes = 0;  // packet size including the frame header
  bool damaged = false;
  int mbw = 0, mbh = 0;
  std::vector<MbInfo> mbs;
};

struct DecodeOptions {
  int max_luma_samples = kMaxLumaSamples;  // lower it to bound work on untrusted input
  size_t max_frames = static_cast<size_t>(-1);
};

struct DecodeSummary {
  bool header_ok = false;
  SeqHeader seq;
  size_t frames_decoded = 0;
  size_t frames_damaged = 0;  // truncated or with a malformed header
};

// Called once per frame in display order with the picture cropped to the display size.
using FrameSink = std::function<void(const Picture&, const FrameInfo&)>;

DecodeSummary decode_stream(const uint8_t* data, size_t size, const FrameSink& sink, const DecodeOptions& opt = {});

}  // namespace ks
