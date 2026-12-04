// Normative signal processing: inverse transforms, dequantisation, intra prediction, motion
// compensation and the in-loop deblocking filter. Encoder-only helpers are marked as such.
#pragma once
#include <cstdint>

#include "common.hpp"

namespace ks {

constexpr int kMaxQp = 51;
constexpr int kNumIntraModes = 11;
constexpr int kNumChromaModes = 4;

// Zigzag scans: scan[i] is the raster position of the i-th coefficient.
extern const uint8_t kScan4[16];
extern const uint8_t kScan8[64];
extern const int8_t kTransform8[8][8];  // the 4x4 matrix is rows 0,2,4,6 / columns 0-3
extern const int8_t kLumaFilter[4][8];   // quarter-pel luma taps
extern const int8_t kChromaFilter[8][4]; // eighth-pel chroma taps

int chroma_qp(int qp);

// Inverse transform of an n x n block (n = 4 or 8) of dequantised coefficients, raster order.
// Writes residuals to res. Normative.
void inverse_transform(const int16_t* coef, int16_t* res, int n);
// Forward transform (encoder only, not normative).
void forward_transform(const int16_t* res, int16_t* coef, int n);

// Dequantisation of levels in raster order (normative) and quantisation (encoder only).
void dequantize(const int16_t* levels, int16_t* coef, int n, int qp);
// Returns the number of non-zero levels. deadzone is in 1/512 of a step (171 = 1/3).
int quantize(const int16_t* coef, int16_t* levels, int n, int qp, int deadzone);

// Availability of reconstructed samples for intra prediction.
struct IntraAvail {
  int mbw = 0, mbh = 0;  // picture size in macroblocks
  int cur_mb = 0;        // raster index of the macroblock being decoded
  int cur_z = 0;         // z-scan index of the first 4x4 luma block of the current block
  bool chroma = false;   // chroma: nothing inside the current macroblock is available
  bool available(int x, int y) const;
};

// Intra prediction of an n x n block at (x0, y0) of plane from reconstructed samples. Normative.
void predict_intra(const Plane& plane, int x0, int y0, int n, int mode, const IntraAvail& av, uint8_t* out);

// Motion compensation into 14-bit intermediate samples (value 64 * sample at integer positions).
void mc_luma(const Plane& ref, int x0, int y0, int w, int h, Mv mv, int32_t* out);
void mc_chroma(const Plane& ref, int x0, int y0, int w, int h, Mv mv, int32_t* out);
// Final prediction from one or two intermediate blocks.
void finish_uni(const int32_t* a, int count, uint8_t* out);
void finish_bi(const int32_t* a, const int32_t* b, int count, uint8_t* out);

// Deblocking filter over a whole decoded picture. Normative.
void deblock_picture(Picture& pic, const MbInfo* mbs, int mbw, int mbh);

// Encoder helpers (not normative).
int satd_block(const uint8_t* a, int astride, const uint8_t* b, int bstride, int w, int h);
int sad_block(const uint8_t* a, int astride, const uint8_t* b, int bstride, int w, int h);

}  // namespace ks
