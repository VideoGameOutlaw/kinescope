# Kinescope bitstream, version 1

This document is the normative description of the format. A decoder written from it alone
must produce the same pictures, sample for sample, as `src/decoder.cpp`. The conformance
streams in `conformance/` with their MD5 sums are the check.

Notation: integers are mathematical integers unless a width is given. `>>` is an arithmetic
shift right (floor division by a power of two, also for negative values). `clip3(a, b, x)`
limits `x` to `[a, b]`; `clip8(x) = clip3(0, 255, x)`. Arrays are zero-based. Multi-byte
header fields are big-endian.

## 1. Stream layout

```
stream   = sequence_header frame_packet*
frame_packet = length:u32 frame_header payload       (length counts frame_header + payload)
```

### 1.1 Sequence header (16 bytes)

| Offset | Size | Field | Rule |
| --- | --- | --- | --- |
| 0 | 4 | magic | ASCII `KNSC` |
| 4 | 1 | version | 1 |
| 5 | 1 | reserved | 0, ignored |
| 6 | 2 | width | even, 2..4096 |
| 8 | 2 | height | even, 2..4096 |
| 10 | 2 | fps numerator | non-zero |
| 12 | 2 | fps denominator | non-zero |
| 14 | 2 | reserved | 0, ignored |

A stream whose header breaks any of these rules decodes to no pictures.

Pictures are YUV 4:2:0 with 8-bit samples. The coded size is the display size rounded up to
a multiple of 16: `CW = (width + 15) & ~15`, `CH = (height + 15) & ~15`, with `CW * CH <= 2^22`.
Chroma planes are `CW/2 x CH/2`. A decoder outputs the top-left `width x height` (and
`width/2 x height/2` chroma) of each decoded picture. `MBW = CW/16`, `MBH = CH/16`.

### 1.2 Frame packet

`length` is read as an unsigned 32-bit value. If fewer bytes remain, the packet is the rest of
the stream (a truncated packet). The frame header is 7 bytes:

| Offset | Size | Field | Rule |
| --- | --- | --- | --- |
| 0 | 1 | type | 0 = I, 1 = P, 2 = B |
| 1 | 4 | poc | display index |
| 5 | 1 | qp | 0..51, initial quantiser of the frame |
| 6 | 1 | flags | 0 = deblocking on, 1 = off; other values are invalid |

A packet whose header is shorter than 7 bytes or has an invalid field is skipped. The rest of
the packet is the arithmetic-coded payload (section 3). Reading past its end yields zero bytes.

## 2. References and output order

The decoder keeps two anchor pictures, `A_old` and `A_new`, both initially a picture with every
sample 128. I and P pictures are anchors; B pictures are never referenced.

- P: list 0 is `A_new`.
- B: list 0 is `A_old`, list 1 is `A_new`.
- After decoding (and deblocking) an I or P picture: `A_old = A_new`, `A_new = current`.

Output is in display order. The decoder holds decoded pictures in a buffer keyed by `poc`
(a later picture with the same `poc` replaces an earlier one) and a counter `next` starting at 0.
After each picture: while the buffer holds `next`, output it and set `next = poc + 1`. If the
buffer then holds more than 8 pictures, output the one with the smallest `poc`, set
`next = poc + 1`, and repeat. At the end of the stream, output everything in `poc` order.
For streams from a conforming encoder the second rule never applies. A picture whose `poc` is
below `next` when it arrives stays in the buffer until one of these rules outputs it.

## 3. Arithmetic decoding

### 3.1 Probability states

Every context holds two 16-bit estimators `fast` and `slow` of the probability that the next
bin is 0, in units of 1/32768. Both start at 16384 at the start of every frame payload. The
probability used for coding is `p0 = (fast + slow) >> 1`. After a bin `b` is decoded:

```
if b == 0: fast += (32768 - fast) >> 4;  slow += (32768 - slow) >> 7
else:      fast -= fast >> 4;            slow -= slow >> 7
```

### 3.2 Decoder

State: `range` (32-bit, initially 0xFFFFFFFF) and `code` (32-bit). Initialisation reads five
bytes: `code = (code << 8) | byte` five times (32-bit arithmetic; the first byte falls out).

```
decode(ctx):
  bound = (range >> 15) * p0(ctx)
  if code < bound: range = bound;  b = 0
  else:            code -= bound;  range -= bound;  b = 1
  update ctx with b;  renormalise;  return b

bypass():
  range >>= 1
  if code >= range: code -= range;  b = 1  else b = 0
  renormalise;  return b

renormalise:
  while range < 2^24: range <<= 8;  code = (code << 8) | next_byte()
```

`next_byte()` returns 0 past the end of the payload. The encoder is the LZMA-style carry-less
range coder with carry propagation (`src/rangecoder.hpp`), flushed with five byte shifts; it is
not normative.

### 3.3 Binarisations

- `TU(ctx, cmax)`: count 1-bins until a 0-bin or `cmax` ones. Unless a context is given per
  bin (as for `mvd`, where `k` is the index of the bin within the TU, starting at 0), every bin
  of the TU uses the same context.
- `EGk` (bypass): `v = 0; while k < 24 and bypass() == 1: v += 1 << k; k += 1`, then
  `for i = k-1 .. 0: v += bypass() << i`.

## 4. Contexts

All contexts are listed in `struct Contexts` (`src/syntax.hpp`); each name below refers to one.

| Context | Count | Selection |
| --- | --- | --- |
| skip[t][n] | 2 x 3 | t = 0 for P, 1 for B; n = number of the left and above macroblocks (of the current picture) that are skipped; a neighbour outside the picture counts as not skipped |
| intra[t] | 2 | t = 0 for P, 1 for B |
| itype[i] | 2 | bin index |
| mpm | 1 | |
| cmode[i] | 2 | bin index |
| ppart[i], bpart[i], bdir[i] | 3, 2, 2 | bin index |
| mvd[c][j] | 2 x 5 | c = 0 for x, 1 for y; j = 0 for the zero flag, `1 + min(k, 3)` for magnitude bin k |
| t8 | 1 | |
| cbp[n] | 4 | n = a + 2b, a/b = the cbp bit of the 8x8 luma block to the left/above: inside the current macroblock the bit already decoded, otherwise the bit of the neighbouring macroblock (0 for a skipped macroblock or outside the picture) |
| cbpc[i] | 2 | i = 0 for U (cbp bit 4), 1 for V (cbp bit 5) |
| dqp[i] | 2 | 0: non-zero flag, 1: every magnitude bin |
| cbf[i] | 2 | 0: luma 4x4, 1: chroma 4x4 |
| sig[c][i], last[c][i] | 3 x 16 each | c: 0 luma 4x4, 1 luma 8x8, 2 chroma; i = scan position for 4x4, position >> 2 for 8x8 |
| gt1[c][i] | 3 x 5 | i = 0 if a level > 1 has been seen in this block, else `min(4, 1 + ones)` |
| lvl[c][i] | 3 x 5 | i = `min(4, greater_than_one_count)`, the same for every bin of the TU |

## 5. Macroblock layer

Macroblocks are coded in raster order. `qp_run` starts at the frame header `qp`. Each
macroblock is parsed completely (modes, vectors, cbp, all coefficient levels) and then
reconstructed (sections 7 and 8); intra blocks are reconstructed one at a time in coding order,
prediction plus residual, so each block's prediction sees the reconstructed blocks before it.

```
macroblock:
  if type != I:  skip = decode(skip[t][n])
  if skip:       (section 5.1)  return
  intra = (type == I) ? 1 : decode(intra[t])
  if intra:
    if decode(itype[0]) == 0: kind = I16
    else kind = decode(itype[1]) ? I4 : I8
    for each luma block k of the kind (1, 4 or 16, in z-order, section 5.3):
      mpm = most_probable_mode(block)
      if decode(mpm): mode = mpm
      else: rem = 4 bypass bins, most significant first; rem = min(rem, 9)
            mode = rem < mpm ? rem : rem + 1
    cmode = 2 * decode(cmode[0]) + decode(cmode[1])
    t8 = kind != I4
  else:
    P: kind = 16x16 if decode(ppart[0]) == 0
            else 16x8 if decode(ppart[1]) == 0
            else (decode(ppart[2]) ? 8x8 : 8x16)
    B: kind = 16x16 if decode(bpart[0]) == 0 else (decode(bpart[1]) ? 8x16 : 16x8)
    for each partition p in order:
      dir = 1 (P); for B: dir = 3 if decode(bdir[0]) == 0 else (decode(bdir[1]) ? 2 : 1)
      for list l in 0, 1 where dir has bit l:
        pred = mv_prediction(p, l)                          (section 6)
        mvx = pred.x + mvd(0);  mvy = pred.y + mvd(1)
        mv = (clip3(-8192, 8191, mvx), clip3(-8192, 8191, mvy))
        store mv for every 8x8 block of p, list l
      store dir as the list usage of every 8x8 block of p
    t8 = decode(t8)
  cbp: for q in 0..3: bit q = decode(cbp[n(q)]); then bit 4 = decode(cbpc[0]), bit 5 = decode(cbpc[1])
  if cbp != 0 and decode(dqp[0]):
    negative = bypass();  m = 1 + TU(dqp[1], 25)
    qp_run = clip3(0, 51, qp_run +/- m)
  the macroblock quantiser is qp_run
  residual (section 7)
```

What later macroblocks and the deblocking filter use of a macroblock: its kind, `t8`, quantiser
and cbp; for each 8x8 block its list usage (intra: none; inter: `dir`; P skip: list 0; B skip:
both) and the vector of each list it uses; for each 4x4 luma block its intra mode (or none).

Partitions in 8x8 units (x, y, w, h): 16x16 = (0,0,2,2); 16x8 = (0,p,2,1); 8x16 = (p,0,1,2);
8x8 = (p&1, p>>1, 1, 1). P pictures use all four; B pictures use 16x16, 16x8 and 8x16.

`mvd(c)`: `if decode(mvd[c][0]) == 0: 0`; else `m = 1 + TU(mvd[c][1 + min(k,3)], 8)` and, if
all eight magnitude bins were 1, `m += EG3`; then the sign is one bypass bin (1 = negative).
Vectors are in quarter luma samples.

### 5.1 Skip

A skipped macroblock has no residual and keeps `qp_run`. In a P picture it uses list 0 with
the 16x16 vector prediction. In a B picture (direct mode) it uses both lists, each with its
own 16x16 prediction, and bi-prediction. Its transform size is treated as 8x8 for deblocking.

### 5.2 Intra modes

| Mode | Prediction |
| --- | --- |
| 0 | planar |
| 1 | DC |
| 2 | vertical (angle 0) |
| 3 | horizontal (angle 0) |
| 4 | vertical, angle -13 |
| 5 | horizontal, angle -13 |
| 6 | diagonal down-right (vertical, angle -32) |
| 7 | vertical, angle +13 |
| 8 | horizontal, angle +13 |
| 9 | vertical, angle +32 (down-left) |
| 10 | horizontal, angle +32 (copies the left column from below, `left[r+c+1]`) |

Chroma uses modes 0 to 3 on the 8x8 chroma block of each plane.

`most_probable_mode`: let `a` be the mode of the 4x4 luma block to the left of the block's
top-left 4x4 block and `b` of the one above it (each 8x8 or 16x16 intra block stores its mode
in all of its 4x4 blocks). A neighbour outside the coded picture or not intra counts as mode 1. The result is `min(a, b)`.

### 5.3 Block order

Luma 4x4 blocks inside a macroblock are numbered in z-order: block k is at
`x4 = (k & 1) + ((k >> 2) & 1) * 2`, `y4 = ((k >> 1) & 1) + ((k >> 3) & 1) * 2`. Intra 8x8
blocks k = 0..3 are at `(k & 1, k >> 1)` in 8x8 units.

## 6. Motion vector prediction

For partition `p` with top-left 8x8 block `(gx, gy)` (picture 8x8 units), width `w` and
first block index `f = (gy & 1) * 2 + (gx & 1)`:

- An 8x8 block is *available* if it lies in the picture and either belongs to an earlier
  macroblock in raster order, or to the current macroblock with a block index
  (`(y & 1) * 2 + (x & 1)`) smaller than `f`.
- Neighbours: A = `(gx-1, gy)`, B = `(gx, gy-1)`, C = `(gx+w, gy-1)`; if C is not available,
  C = `(gx-1, gy-1)`.
- A neighbour is *usable* for list l if it is available and uses list l (intra blocks use none).
- C falls back to `(gx-1, gy-1)` only when it is unavailable, not when it is available but
  unusable.
- No usable neighbour: (0, 0). Exactly one: its vector. Otherwise the component-wise median of
  the three, with unusable neighbours counted as (0, 0).

## 7. Residual

For q = 0..3 with cbp bit q set: if t8, one 8x8 block (category 1). Otherwise four 4x4 blocks
(the 4x4 blocks of quadrant q in raster order), each preceded by `decode(cbf[0])`. Then for
each chroma plane whose cbp bit is set, four 4x4 blocks in raster order, each preceded by
`decode(cbf[1])`. An 8x8 quadrant of an I16 macroblock is the corresponding quarter of its
16x16 prediction.

### 7.1 Coefficient block

Coefficient arrays are indexed `[row][column]`; raster position `p` is row `p / n`, column
`p % n`. N = 16 or 64 coefficients in zigzag order (`kScan4`, `kScan8` in `src/dsp.cpp`: the usual
diagonal zigzag of H.264 4x4 frame blocks and of JPEG 8x8 blocks; listed in the appendix).

```
last = N - 1
for i in 0 .. N-2:
  if decode(sig[c][s(i)]):
    significant[i] = 1
    if decode(last[c][s(i)]): last = i; break
significant[last] = 1
ones = 0; big = 0
for i = last down to 0 where significant[i]:
  if decode(gt1[c][big ? 0 : min(4, 1 + ones)]) == 0: m = 1; ones += 1
  else: v = TU(lvl[c][min(4, big)], 14); if v == 14: v += EG0
        m = min(v + 2, 32767); big += 1
  level[scan[i]] = bypass() ? -m : m
```

### 7.2 Dequantisation

`levelScale = {40, 45, 51, 57, 64, 72}`. For an n x n block (n = 4 or 8) with quantiser `QP`
(luma: the macroblock quantiser; chroma: `QPc` from the table below), `bd = log2(n) + 3`:

```
coef = clip3(-32768, 32767, (((level * 16 * levelScale[QP % 6]) << (QP / 6)) + (1 << (bd - 1))) >> bd)
```

`QPc = QP` for QP < 30; for 30..43 it is `29 30 31 32 33 33 34 34 35 35 36 36 37 37`; above
43 it is `QP - 6`.

### 7.3 Inverse transform

`T8` is the 8x8 matrix `kTransform8` in the appendix (the HEVC core transform); the 4x4
matrix is `T4[k][i] = T8[2k][i]` for i < 4. With `S16(x) = clip3(-32768, 32767, x)`:

```
mid[i][j] = S16((sum_k T[k][i] * coef[k][j] + 64) >> 7)
res[i][j] = S16((sum_k T[k][j] * mid[i][k] + 2048) >> 12)
sample = clip8(pred + res)
```

A block without coefficients has `res = 0`.

## 8. Prediction

### 8.1 Intra

Reference samples for an n x n block at (x0, y0): `left[i] = (x0-1, y0+i)` and
`top[i] = (x0+i, y0-1)` for i = 0..2n-1, and the corner `(x0-1, y0-1)`, taken from the current
picture before deblocking. A luma sample is available if it lies in the coded picture and its
macroblock precedes the current one in raster order, or it is in the current macroblock in a
4x4 block whose z-order index is smaller than the first 4x4 block of the current block. For
chroma only earlier macroblocks count.

Substitution: arrange the samples from `left[2n-1]` up to `left[0]`, then the corner, then
`top[0]` to `top[2n-1]`. If none is available all are 128. Otherwise every unavailable sample
before the first available one takes its value, and every later unavailable sample takes the
value of the sample before it in this order.

With `L[0] = T[0] = corner`, `L[1+i] = left[i]`, `T[1+i] = top[i]`, `lg = log2(n)`:

- Planar: `((n-1-x) L[1+y] + (x+1) T[1+n] + (n-1-y) T[1+x] + (y+1) L[1+n] + n) >> (lg+1)`.
- DC: `(sum of T[1..n] and L[1..n] + n) >> (lg+1)` everywhere.
- Angular, vertical family with angle A: `ref[k] = T[k]` for k = 0..2n. If A < 0, also
  `ref[k] = L[(k * inv + 128) >> 8]` for k = -1 down to `(n * A) >> 5`, with inv = -630 for
  A = -13 and -256 for A = -32. Then for row r and column c: `pos = (r+1) A`, `i = c + (pos >> 5) + 1`,
  `f = pos & 31`, `pred = f ? ((32-f) ref[i] + f ref[i+1] + 16) >> 5 : ref[i]`.
- Horizontal family: the same with L and T exchanged, and the value for (r, c) is written to
  row c, column r (transposed). In the vertical family it goes to row r, column c.

### 8.2 Inter

Luma uses the 8-tap quarter-sample filters, chroma the 4-tap eighth-sample filters
(`kLumaFilter`, `kChromaFilter` in the appendix; the HEVC filters). For a block at (x0, y0) of w x h samples
and vector (mx, my) (chroma: same vector in eighth samples, block at (x0/2, y0/2)):
`ix = x0 + (mx >> 2)`, `fx = mx & 3` (chroma `>> 3`, `& 7`), likewise for y. Reference samples
outside the coded picture (`CW x CH`, chroma `CW/2 x CH/2`) take the value of the nearest
sample (coordinates clamped). References are the anchors after deblocking. Vectors may point
arbitrarily far outside; clamping makes the result well defined.
With taps `c` and `t = 3` (luma) or `t = 1` (chroma):

```
fx = fy = 0:  P = 64 * R[y][x]
fy = 0:       P = sum_k cx[k] R[y][x + k - t]
fx = 0:       P = sum_k cy[k] R[y + k - t][x]
both:         H[y'] = sum_k cx[k] R[y'][x + k - t] for the needed rows, P = (sum_k cy[k] H[y + k - t]) >> 6
```

Uni-prediction: `clip8((P + 32) >> 6)`. Bi-prediction: `clip8((P0 + P1 + 64) >> 7)`.

## 9. Deblocking

When the frame flag allows it, after all macroblocks of a picture are reconstructed. Edges are
processed in this order: luma vertical edges, chroma vertical edges, luma horizontal edges,
chroma horizontal edges, each in raster order of 4x4 luma blocks (or of chroma samples).

A luma edge is the left (or top) side of a 4x4 block, not on the border of the coded picture
(the area beyond the display size is filtered like the rest). It is
considered if it lies on a multiple of 8 within the macroblock, or if the macroblock of the
q-side block (right or below) has `t8 = 0`. Strength between blocks P and Q:

- 2 if either is in an intra macroblock;
- 1 if either 4x4 luma block has coefficients, meaning its `cbf` was 1 (for 8x8 transforms: the
  cbp bit of its 8x8 block is set); chroma coefficients do not count;
- 1 if the 8x8 blocks use different lists, or a used list has vectors that differ by 4 or more
  in either component;
- 0 otherwise (not filtered).

`q = (QP_P + QP_Q + 1) >> 1`, `beta = q < 16 ? 0 : (q <= 28 ? q - 10 : 2q - 38)`,
`tc = tcTable(q + (bS == 2 ? 2 : 0))` with
`tcTable(v) = v < 18 ? 0 : max(1, ((v - 16)^2 + 32) >> 6)` for v clipped to 0..53.
A segment of 4 lines is skipped if `tc == 0` or `dp0 + dq0 + dp3 + dq3 >= beta`, where
`dpL = |p2 - 2p1 + p0|` on line L. Otherwise, with `side = (beta + (beta >> 1)) >> 3`,
`fp = dp0 + dp3 < side`, `fq = dq0 + dq3 < side`, for each line:

```
d = (9 (q0 - p0) - 3 (q1 - p1) + 8) >> 4
if |d| < 10 tc:
  d = clip3(-tc, tc, d);  p0' = clip8(p0 + d);  q0' = clip8(q0 - d)
  if fp: p1' = clip8(p1 + clip3(-(tc>>1), tc>>1, (((p2 + p0 + 1) >> 1) - p1 + d) >> 1))
  if fq: q1' = clip8(q1 + clip3(-(tc>>1), tc>>1, (((q2 + q0 + 1) >> 1) - q1 - d) >> 1))
```

(all inputs are the values before this line is filtered). Chroma edges lie on macroblock
borders only and are filtered, one line at a time, where the luma strength of the
corresponding 4x4 blocks (the luma 4x4 blocks containing luma sample `(2x, 2y)` of chroma sample
`(x, y)` on each side) is 2, with no `beta` or side test: `tc = tcTable(QPc(q) + 2)`,
`d = clip3(-tc, tc, (4 (q0 - p0) + p1 - q1 + 4) >> 3)`, `p0' = clip8(p0 + d)`, `q0' = clip8(q0 - d)`.

## 10. Limits and error handling

Vectors are clipped as stated; level magnitudes are capped at 32767; Exp-Golomb prefixes at 24
bins; the remaining intra mode at 9. With these rules every bit string decodes to some picture,
and memory is bounded by the header limits (four pictures plus at most nine in the output
buffer).

## Appendix: tables

Zigzag scans, `scan[i]` = raster position of the i-th coefficient:

```
kScan4 = 0 1 4 8 5 2 3 6 9 12 13 10 7 11 14 15
kScan8 = 0 1 8 16 9 2 3 10 17 24 32 25 18 11 4 5 12 19 26 33 40 48 41 34 27 20 13 6 7 14 21 28
         35 42 49 56 57 50 43 36 29 22 15 23 30 37 44 51 58 59 52 45 38 31 39 46 53 60 61 54 47 55 62 63
```

Transform, `kTransform8[k][i]` (row k):

```
64  64  64  64  64  64  64  64
89  75  50  18 -18 -50 -75 -89
83  36 -36 -83 -83 -36  36  83
75 -18 -89 -50  50  89  18 -75
64 -64 -64  64  64 -64 -64  64
50 -89  18  75 -75 -18  89 -50
36 -83  83 -36 -36  83 -83  36
18 -50  75 -89  89 -75  50 -18
```

Interpolation taps, `kLumaFilter[f]` for quarter position f and `kChromaFilter[f]` for eighth
position f:

```
luma 0: 0 0 0 64 0 0 0 0         chroma 0: 0 64 0 0      chroma 4: -4 36 36 -4
luma 1: -1 4 -10 58 17 -5 1 0    chroma 1: -2 58 10 -2   chroma 5: -4 28 46 -6
luma 2: -1 4 -11 40 40 -11 4 -1  chroma 2: -4 54 16 -2   chroma 6: -2 16 54 -4
luma 3: 0 1 -5 17 58 -10 4 -1    chroma 3: -6 46 28 -4   chroma 7: -2 10 58 -2
```
