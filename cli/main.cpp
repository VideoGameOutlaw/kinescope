// kinescope: command-line encoder, decoder and analysis tool.
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

#include "src/decoder.hpp"
#include "src/encoder.hpp"
#include "src/media.hpp"
#include "src/syntax.hpp"

using namespace ks;

namespace {

int usage() {
  std::fprintf(stderr,
               "usage:\n"
               "  kinescope synth NAME WIDTHxHEIGHT FRAMES out.y4m   (names: orbit pan zoom grain cut fade)\n"
               "  kinescope encode in.y4m out.ksc [--qp N | --crf N | --bitrate KBPS [--vbv KBITS]]\n"
               "                   [--bframes N] [--keyint N] [--no-scenecut] [--no-deblock] [--aq] [--fast]\n"
               "                   [--recon recon.y4m]\n"
               "  kinescope decode in.ksc out.y4m\n"
               "  kinescope md5 in.ksc                 MD5 of the decoded frames\n"
               "  kinescope analyze in.ksc [--source src.y4m] [--yuv frames.yuv]   per-frame JSON on stdout\n"
               "  kinescope compare a.y4m b.y4m        PSNR and SSIM\n"
               "  kinescope hash FILE                  MD5 of a file\n");
  return 2;
}

bool load_y4m(const std::string& path, Video& v) {
  std::vector<uint8_t> data;
  std::string err;
  if (!read_file(path, data)) {
    std::fprintf(stderr, "cannot read %s\n", path.c_str());
    return false;
  }
  if (!parse_y4m(data, v, err)) {
    std::fprintf(stderr, "%s: %s\n", path.c_str(), err.c_str());
    return false;
  }
  if (v.frames.empty()) {
    std::fprintf(stderr, "%s: no frames\n", path.c_str());
    return false;
  }
  return true;
}

bool to_int(const char* s, int& v) {
  char* end = nullptr;
  const long x = std::strtol(s, &end, 10);
  if (!end || *end || x < -1000000 || x > 1000000000) return false;
  v = static_cast<int>(x);
  return true;
}

double psnr_yuv(const Picture& a, const Picture& b) {
  return (6 * psnr_plane(a.p[0], b.p[0]) + psnr_plane(a.p[1], b.p[1]) + psnr_plane(a.p[2], b.p[2])) / 8;
}

int cmd_encode(int argc, char** argv) {
  if (argc < 4) return usage();
  EncoderConfig cfg;
  std::string recon;
  for (int i = 4; i < argc; ++i) {
    const std::string a = argv[i];
    auto num = [&](int& out) {
      if (i + 1 >= argc || !to_int(argv[i + 1], out)) {
        std::fprintf(stderr, "%s needs a number\n", a.c_str());
        std::exit(2);
      }
      ++i;
    };
    if (a == "--qp") num(cfg.qp);
    else if (a == "--crf") num(cfg.crf);
    else if (a == "--bitrate") num(cfg.bitrate_kbps);
    else if (a == "--vbv") num(cfg.vbv_kbits);
    else if (a == "--bframes") num(cfg.bframes);
    else if (a == "--keyint") num(cfg.keyint);
    else if (a == "--no-scenecut") cfg.scenecut = false;
    else if (a == "--no-deblock") cfg.deblock = false;
    else if (a == "--aq") cfg.aq = true;
    else if (a == "--fast") cfg.fast = true;
    else if (a == "--recon" && i + 1 < argc) recon = argv[++i];
    else return usage();
  }
  if (cfg.qp < 0 || cfg.qp > 51 || cfg.crf > 51 || cfg.bframes < 0 || cfg.bframes > 7) {
    std::fprintf(stderr, "qp and crf must be 0..51, bframes 0..7\n");
    return 2;
  }
  Video v;
  if (!load_y4m(argv[2], v)) return 1;
  const EncodeResult r = encode_sequence(v.frames, v.fps_num, v.fps_den, cfg);
  if (r.stream.empty()) {
    std::fprintf(stderr, "cannot encode this picture size or frame rate\n");
    return 1;
  }
  if (!write_file(argv[3], r.stream)) {
    std::fprintf(stderr, "cannot write %s\n", argv[3]);
    return 1;
  }
  double psnr = 0;
  for (size_t i = 0; i < v.frames.size(); ++i) psnr += psnr_yuv(v.frames[i], r.recon[i]);
  const double secs = static_cast<double>(v.frames.size()) * v.fps_den / v.fps_num;
  std::string types;
  for (const FrameStat& s : r.stats) types += "IPB"[s.type];
  std::printf("frames %zu  bytes %zu  kbps %.1f  psnr-yuv %.3f  vbv-underflows %d\n", v.frames.size(), r.stream.size(),
              static_cast<double>(r.stream.size()) * 8 / secs / 1000, psnr / static_cast<double>(v.frames.size()),
              r.vbv_underflows);
  std::printf("coding order %s\n", types.c_str());
  std::printf("recon md5 %s\n", frames_md5(r.recon).c_str());
  if (!recon.empty()) {
    Video rv;
    rv.fps_num = v.fps_num;
    rv.fps_den = v.fps_den;
    rv.frames = r.recon;
    if (!write_file(recon, serialize_y4m(rv))) return 1;
  }
  return 0;
}

int cmd_decode(int argc, char** argv, bool write) {
  if (argc < (write ? 4 : 3)) return usage();
  std::vector<uint8_t> data;
  if (!read_file(argv[2], data)) {
    std::fprintf(stderr, "cannot read %s\n", argv[2]);
    return 1;
  }
  SeqHeader seq;
  if (!parse_seq_header(data.data(), data.size(), seq)) {
    std::fprintf(stderr, "not a Kinescope stream\n");
    return 1;
  }
  // Frames are hashed and written as they come out of the decoder, so memory does not grow with
  // the number of frames in the stream.
  std::FILE* out = nullptr;
  if (write && !(out = std::fopen(argv[3], "wb"))) {
    std::fprintf(stderr, "cannot write %s\n", argv[3]);
    return 1;
  }
  Md5 md5;
  size_t frames = 0;
  bool io_ok = true;
  const DecodeSummary s = decode_stream(data.data(), data.size(), [&](const Picture& p, const FrameInfo&) {
    if (out) {
      std::string head = "FRAME\n";
      if (frames == 0)
        head = "YUV4MPEG2 W" + std::to_string(p.width()) + " H" + std::to_string(p.height()) + " F" +
               std::to_string(seq.fps_num) + ":" + std::to_string(seq.fps_den) + " Ip A1:1 C420jpeg\n" + head;
      io_ok = io_ok && std::fwrite(head.data(), 1, head.size(), out) == head.size();
    }
    for (int c = 0; c < 3; ++c) {
      md5.add(p.p[c].px.data(), p.p[c].px.size());
      if (out) io_ok = io_ok && std::fwrite(p.p[c].px.data(), 1, p.p[c].px.size(), out) == p.p[c].px.size();
    }
    ++frames;
  });
  if (out && std::fclose(out) != 0) io_ok = false;
  if (!s.header_ok) {
    std::fprintf(stderr, "not a Kinescope stream\n");
    return 1;
  }
  if (!io_ok) {
    std::fprintf(stderr, "cannot write %s\n", argv[3]);
    return 1;
  }
  std::printf("frames %zu  damaged %zu  md5 %s\n", frames, s.frames_damaged, md5.hex().c_str());
  return s.frames_damaged ? 3 : 0;
}

int cmd_analyze(int argc, char** argv) {
  if (argc < 3) return usage();
  std::string source, yuv;
  for (int i = 3; i + 1 < argc; i += 2) {
    const std::string a = argv[i];
    if (a == "--source") source = argv[i + 1];
    else if (a == "--yuv") yuv = argv[i + 1];
    else return usage();
  }
  std::vector<uint8_t> data;
  if (!read_file(argv[2], data)) return 1;
  Video src;
  if (!source.empty() && !load_y4m(source, src)) return 1;
  std::vector<uint8_t> raw;
  std::string out = "{\"frames\":[";
  size_t n = 0;
  const DecodeSummary s = decode_stream(data.data(), data.size(), [&](const Picture& p, const FrameInfo& f) {
    char buf[256];
    std::snprintf(buf, sizeof buf, "%s{\"poc\":%u,\"type\":\"%c\",\"qp\":%d,\"bytes\":%zu", n ? "," : "", f.poc,
                  "IPB"[f.type], f.qp, f.bytes);
    out += buf;
    if (f.poc < src.frames.size()) {
      const Picture& o = src.frames[f.poc];
      std::snprintf(buf, sizeof buf, ",\"psnr\":%.3f,\"ssim\":%.5f", psnr_plane(o.p[0], p.p[0]),
                    ssim_luma(o.p[0], p.p[0]));
      out += buf;
    }
    out += ",\"mb\":[";
    for (size_t i = 0; i < f.mbs.size(); ++i) {
      const MbInfo& m = f.mbs[i];
      std::snprintf(buf, sizeof buf, "%s[%d,%d,%u,%d", i ? "," : "", m.kind, m.qp, m.bits, m.intra ? 0 : m.use[0]);
      out += buf;
      if (!m.intra)
        for (int b = 0; b < 4; ++b)
          for (int l = 0; l < 2; ++l) {
            std::snprintf(buf, sizeof buf, ",%d,%d", (m.use[b] >> l) & 1 ? m.mv[b][l].x : 0,
                          (m.use[b] >> l) & 1 ? m.mv[b][l].y : 0);
            out += buf;
          }
      out += "]";
    }
    out += "]}";
    ++n;
    if (!yuv.empty())
      for (int c = 0; c < 3; ++c) raw.insert(raw.end(), p.p[c].px.begin(), p.p[c].px.end());
  });
  if (!s.header_ok) return 1;
  char tail[160];
  std::snprintf(tail, sizeof tail, "],\"width\":%d,\"height\":%d,\"fps\":[%d,%d],\"mbw\":%d,\"mbh\":%d}\n", s.seq.width,
                s.seq.height, s.seq.fps_num, s.seq.fps_den, s.seq.coded_width() / 16, s.seq.coded_height() / 16);
  out += tail;
  std::fputs(out.c_str(), stdout);
  if (!yuv.empty() && !write_file(yuv, raw)) return 1;
  return 0;
}

int cmd_compare(int argc, char** argv) {
  if (argc < 4) return usage();
  Video a, b;
  if (!load_y4m(argv[2], a) || !load_y4m(argv[3], b)) return 1;
  if (a.frames.size() != b.frames.size() || a.frames[0].width() != b.frames[0].width() ||
      a.frames[0].height() != b.frames[0].height()) {
    std::fprintf(stderr, "the two files differ in size or frame count\n");
    return 1;
  }
  double py = 0, pyuv = 0, ss = 0;
  for (size_t i = 0; i < a.frames.size(); ++i) {
    py += psnr_plane(a.frames[i].p[0], b.frames[i].p[0]);
    pyuv += psnr_yuv(a.frames[i], b.frames[i]);
    ss += ssim_luma(a.frames[i].p[0], b.frames[i].p[0]);
  }
  const double n = static_cast<double>(a.frames.size());
  std::printf("psnr-y %.3f  psnr-yuv %.3f  ssim-y %.5f\n", py / n, pyuv / n, ss / n);
  return 0;
}

}  // namespace

int main(int argc, char** argv) {
  if (argc < 2) return usage();
  const std::string cmd = argv[1];
  if (cmd == "synth") {
    int w = 0, h = 0, frames = 0;
    if (argc < 6 || std::sscanf(argv[3], "%dx%d", &w, &h) != 2 || !to_int(argv[4], frames)) return usage();
    Video v;
    if (!synthesize(argv[2], w, h, frames, v)) {
      std::fprintf(stderr, "unknown sequence or bad size\n");
      return 2;
    }
    return write_file(argv[5], serialize_y4m(v)) ? 0 : 1;
  }
  if (cmd == "hash" && argc == 3) {
    std::vector<uint8_t> data;
    if (!read_file(argv[2], data)) return 1;
    std::printf("%s\n", md5_hex(data.data(), data.size()).c_str());
    return 0;
  }
  if (cmd == "encode") return cmd_encode(argc, argv);
  if (cmd == "decode") return cmd_decode(argc, argv, true);
  if (cmd == "md5") return cmd_decode(argc, argv, false);
  if (cmd == "analyze") return cmd_analyze(argc, argv);
  if (cmd == "compare") return cmd_compare(argc, argv);
  return usage();
}
