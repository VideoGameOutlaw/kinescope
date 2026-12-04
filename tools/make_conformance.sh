#!/bin/sh
# Regenerates conformance/: small streams from the synthetic sequences, with the MD5 of each
# stream and of its decoded frames. Usage: tools/make_conformance.sh [path-to-kinescope-binary]
set -eu
here=$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)
bin=${1:-$here/build/release/kinescope}
dir="$here/conformance"
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
manifest="$dir/manifest.txt"
echo "# file seq width height frames qp bframes keyint flags stream-md5 decoded-md5" > "$manifest"
# name seq w h frames qp bframes keyint flags
while read -r name seq w h frames qp bf ki flags; do
  "$bin" synth "$seq" "${w}x${h}" "$frames" "$tmp/src.y4m"
  set -- --qp "$qp" --bframes "$bf" --keyint "$ki"
  case "$flags" in *aq*) set -- "$@" --aq ;; esac
  case "$flags" in *nodeblock*) set -- "$@" --no-deblock ;; esac
  case "$flags" in *crf*) set -- "$@" --crf "$qp" ;; esac
  case "$flags" in *abr*) set -- "$@" --bitrate "$((qp * 10))" ;; esac
  "$bin" encode "$tmp/src.y4m" "$dir/$name.ksc" "$@" > /dev/null
  smd5=$("$bin" hash "$dir/$name.ksc")
  dmd5=$("$bin" md5 "$dir/$name.ksc" | awk '{print $NF}')
  echo "$name.ksc $seq $w $h $frames $qp $bf $ki $flags $smd5 $dmd5" >> "$manifest"
done <<LIST
orbit-b2 orbit 64 48 10 26 2 60 -
pan-p-only pan 96 64 8 32 0 60 -
zoom-odd-aq zoom 70 38 6 22 1 60 aq
grain-nodeblock grain 64 48 6 38 3 60 nodeblock
cut-scenecut cut 64 48 12 30 2 60 -
fade-crf fade 64 48 12 28 2 4 crf
orbit-intra orbit 64 48 6 34 0 1 -
pan-abr pan 64 48 10 20 2 60 abr
LIST
echo "wrote $manifest"
