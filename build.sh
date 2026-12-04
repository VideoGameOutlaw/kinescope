#!/bin/sh
# Builds Kinescope without CMake. Usage: ./build.sh [release|debug|sanitize] [CXX]
# Output goes to build/<mode>/. Works from any directory.
set -eu
here=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
mode=${1:-release}
cxx=${2:-${CXX:-c++}}
out="$here/build/$mode"
common="-std=c++20 -Wall -Wextra -Wshadow -ffp-contract=off -I$here"
case "$mode" in
  release) flags="-O2" ;;
  debug) flags="-O0 -g" ;;
  sanitize) flags="-O1 -g -fsanitize=address,undefined -fno-sanitize-recover=all -fno-omit-frame-pointer" ;;
  *) echo "unknown mode: $mode" >&2; exit 2 ;;
esac
mkdir -p "$out/obj"
objs=""
for src in "$here"/src/*.cpp; do
  obj="$out/obj/$(basename "$src" .cpp).o"
  $cxx $common $flags -c "$src" -o "$obj"
  objs="$objs $obj"
done
for pair in kinescope:cli/main.cpp ks_tests:tests/tests.cpp ks_fuzz:fuzz/fuzz_decode.cpp ks_bench:bench/bench.cpp; do
  name=${pair%%:*}
  file=${pair#*:}
  [ -f "$here/$file" ] || continue
  # shellcheck disable=SC2086
  $cxx $common $flags "$here/$file" $objs -o "$out/$name"
done
echo "built $mode binaries in $out"
