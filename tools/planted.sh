#!/bin/sh
# Plants one bug at a time in a scratch copy of the sources and checks that the tests fail.
# Usage: tools/planted.sh [CXX]. Exits non-zero if any planted bug goes unnoticed.
set -eu
here=$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)
cxx=${1:-${CXX:-c++}}
work=$(mktemp -d "${TMPDIR:-/tmp}/kinescope-planted.XXXXXX")
trap 'rm -rf "$work"' EXIT
missed=0
total=0
plant() {
  file=$1 expr=$2 what=$3
  total=$((total + 1))
  rm -rf "$work/tree"
  mkdir -p "$work/tree"
  cp -R "$here/src" "$here/cli" "$here/tests" "$here/fuzz" "$here/bench" "$here/conformance" "$here/build.sh" "$work/tree/"
  perl -0pi -e "$expr" "$work/tree/$file"
  if cmp -s "$here/$file" "$work/tree/$file"; then
    echo "NOT APPLIED  $what"
    missed=$((missed + 1))
    return
  fi
  if ! sh "$work/tree/build.sh" release "$cxx" > "$work/build.log" 2>&1; then
    echo "BUILD FAILED $what"
    missed=$((missed + 1))
    return
  fi
  if "$work/tree/build/release/ks_tests" "$work/tree" > "$work/test.log" 2>&1; then
    echo "MISSED       $what"
    missed=$((missed + 1))
  else
    caught=$(awk '/^[a-z_]+$/ { name = $1 } /^  FAILED/ { printf "%s ", name }' "$work/test.log")
    echo "caught       $what  (failed: $caught)"
  fi
}
plant src/syntax.cpp 's/int cx = gx \+ r\.w, cy = gy - 1;/int cx = gx + r.w + 1, cy = gy - 1;/' \
  "motion vector prediction: above-right neighbour one block too far"
plant src/syntax.cpp 's/if \(usable == 1\) return cand\[last\];/if (usable == 1) return cand[0];/' \
  "motion vector prediction: single-candidate rule takes the wrong neighbour"
plant src/dsp.cpp 's/if \(p\.intra \|\| q\.intra\) return 2;/if (p.intra || q.intra) return 1;/' \
  "deblocking: boundary strength of intra edges 1 instead of 2"
plant src/dsp.cpp 's/if \(c == 0 \|\| c == 2\) return true;/if (c == 0) return true;/' \
  "deblocking: internal 8x8 edges skipped"
plant src/rangecoder.hpp 's/(int bypass\(\) \{.*?)while \(range_ < \(1u << 24\)\)/$1while (range_ < (1u << 23))/s' \
  "arithmetic decoder: renormalisation threshold off by one bit"
plant src/rangecoder.hpp 's/fast = static_cast<uint16_t>\(fast \+ \(\(32768u - fast\) >> 4\)\);/fast = static_cast<uint16_t>(fast + ((32768u - fast) >> 5));/' \
  "probability update: wrong adaptation rate"
plant src/decoder.cpp 's/if \(!flush && reorder\.size\(\) <= 8\) return;/if (!flush \&\& reorder.size() <= 0) return;/' \
  "B-frame reordering: pictures output in decoding order"
plant src/decoder.cpp 's/const Picture\* refs\[2\] = \{fh_\.type == kFrameB \? ref0_ : ref1_, ref1_\};/const Picture* refs[2] = {ref1_, ref1_};/' \
  "B-frame references: list 0 reads the future anchor"
plant src/dsp.cpp 's/\{-1, 4, -11, 40, 40, -11, 4, -1\}/{-1, 4, -11, 41, 39, -11, 4, -1}/' \
  "interpolation: half-sample filter taps"
plant src/dsp.cpp 's/\{true, -13\}, \{false, -13\}/{true, -11}, {false, -13}/' \
  "intra: prediction angle of mode 4"
plant src/dsp.cpp 's/const uint8_t kChromaQp\[14\] = \{29, 30, 31, 32, 33, 33,/const uint8_t kChromaQp[14] = {29, 30, 31, 32, 33, 34,/' \
  "chroma quantiser table entry"
plant src/writer.hpp 's/s\.bypass\(v < 0\);\n\}\n\ntemplate <class S>\nvoid put_block/s.bypass(v > 0);\n}\n\ntemplate <class S>\nvoid put_block/' \
  "encoder: motion vector difference sign inverted"
plant src/encoder.cpp 's/cuts\[i\] = costs\[i\]\.inter_dc \* 10 > costs\[i\]\.intra \* 7;/cuts[i] = costs[i].inter * 10 > costs[i].intra * 9;/' \
  "scene-cut detector threshold"
echo "$((total - missed)) of $total planted bugs caught"
[ "$missed" -eq 0 ]
