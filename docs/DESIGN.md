# Design notes

## Layout

| Path | What |
| --- | --- |
| `src/rangecoder.*` | range encoder and decoder, probability states, bit-cost table |
| `src/dsp.*` | normative signal processing: transforms, dequantisation, intra prediction, interpolation, deblocking; plus encoder helpers (forward transform, quantisation, SAD, SATD) |
| `src/syntax.*` | headers, the context set, partition shapes, motion vector prediction, most probable mode, context selection |
| `src/decoder.*` | the decoder: packet parsing, macroblock parsing, reconstruction, reference and output management |
| `src/writer.hpp` | the encoder's syntax writer, templated over a real coder or a cost counter |
| `src/frame_encoder.*` | one picture: motion search, candidates, rate-distortion choice, reconstruction |
| `src/encoder.*` | lookahead, scene cuts, GOP plan, rate control, the sequence loop |
| `src/media.cpp`, `metrics.cpp`, `synth.cpp` | Y4M, MD5, PSNR, SSIM, BD-rate, synthetic sequences |
| `cli/`, `tests/`, `fuzz/`, `bench/` | the command-line tool, tests, fuzz driver, measurements |
| `web/` | the viewer (`web/dist` is generated) |

## Choices

**Borrowed, deliberately.** The integer transform matrices, the quantiser and dequantiser scales,
the interpolation filters, the chroma QP table and the shape of the deblocking filter come from
HEVC; the significance-map coefficient coding and median vector prediction follow H.264. These
are well-studied, exactly specified in integers, and let the work go into the encoder and the
tooling. Everything else is Kinescope's own: the macroblock syntax, the context set, the
two-rate probability estimator on an LZMA-style range coder, the intra mode set and its
coding, the strength rules and thresholds of the deblocking filter, the GOP and reference model.

**Two-rate probabilities.** A single exponential estimator must choose between fast adaptation
and low noise. Averaging a 1/16 and a 1/128 estimator gets most of both. In the range-coder
test (200,000 bins from four skewed sources) it codes below 0.62 bits per bin.

**Macroblocks, not a quadtree.** A fixed 16x16 grid with 8x8 and 4x4 subdivisions keeps
neighbour availability simple to specify (raster order plus z-order inside the macroblock),
which matters for a decoder written from the document.

**Two references, non-reference B-frames.** P-frames reference the previous anchor; B-frames
the anchors on each side, and nothing references a B-frame. This needs no reference lists or
reference picture marking in the bitstream, and the decoder's output rule is a simple reorder
buffer keyed by display index.

**Rate-distortion decision by actually coding.** The encoder quantises and reconstructs every
candidate, and counts its bits with the same writer that produces the stream, over a copy of
the live contexts. This is slower than estimating, but it makes the decision honest and keeps
one code path for syntax.

**Integer everything that matters.** Lambdas are a fixed-point table, the bit-cost table is
built with an integer logarithm, the rate model and VBV buffer are 64-bit integers, the
lookahead costs are sums of absolute differences. Floating point appears only in measurement
(PSNR, SSIM, BD-rate) and in the viewer.

**The decoder trusts nothing.** Picture size is capped by the header rules; vectors, levels,
quantisers, modes and Exp-Golomb prefixes are clamped; reading past a payload yields zeros;
references that do not exist yet are a grey picture; the reorder buffer is bounded. The fuzz
driver and the sanitizer job check this.

## What would come next

Sub-8x8 motion partitions, more reference frames, weighted prediction (fades currently cost as
much as a cut), rate-distortion optimised quantisation, a B-pyramid with adaptive B-frame
placement, frame-level threading, and a WebAssembly build of the decoder for the viewer.
