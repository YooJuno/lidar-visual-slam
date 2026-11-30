#!/usr/bin/env bash
set -euo pipefail
if [[ $# != 5 && (${6:-} != panorama || $# != 6) ]]; then
  printf 'Usage: %s PROJECT_SCAN KITTI_SEQUENCE FIRST COUNT OUTPUT_DIR [panorama]\n' "$0" >&2
  exit 2
fi

tool=$1
sequence=$2
first=$3
count=$4
output=$5
view_options=()
asset=projection
if [[ $# == 6 ]]; then
  view_options=(panorama)
  asset=panorama
fi
if [[ ! $first =~ ^[0-9]+$ || ! $count =~ ^[1-9][0-9]*$ ]]; then
  printf 'FIRST and COUNT must be nonnegative and positive integer values, respectively.\n' >&2
  exit 2
fi
first=$((10#$first))
mkdir -p "$output"
frames="$(mktemp -d)"
trap 'rm -r -- "$frames"' EXIT
printf 'frame,raw_scan_points,projected_pixels\n' > "$output/projection.csv"
for ((index = 0; index < count; ++index)); do
  printf -v image '%s/%06d.png' "$frames" "$index"
  "$tool" "$sequence" "$((first + index))" "$image" "${view_options[@]}" >> "$output/projection.csv"
done
ffmpeg -y -v error -framerate 10 -i "$frames/%06d.png" \
  -vf 'scale=960:-2:flags=lanczos' -c:v libx264 -pix_fmt yuv420p -movflags +faststart \
  "$output/$asset.mp4"
ffmpeg -y -v error -i "$output/$asset.mp4" -filter_complex_threads 1 \
  -filter_complex '[0:v]fps=8,scale=720:-1:flags=lanczos,split[a][b];[a]palettegen=max_colors=96[p];[b][p]paletteuse=dither=bayer' \
  -loop 0 "$output/$asset.gif"
