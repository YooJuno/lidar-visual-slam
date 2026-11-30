#!/usr/bin/env bash
set -euo pipefail

usage() {
  printf 'Usage:\n  %s odometry KITTI_SEQUENCE OUTPUT_DIR [FIRST COUNT]\n  %s stereo|lidar-grid|fusion KITTI_SEQUENCE OUTPUT_DIR MOTION.txt\n' "$0" "$0" >&2
  exit 2
}

[[ $# -ge 3 ]] || usage
mode=$1
input="$(realpath "$2")"
output="$(realpath -m "$3")"
root="$(cd "$(dirname "$0")/.." && pwd)"
shift 3
parent="$(dirname "$output")"
mkdir -p -- "$parent"
mounts=()
case "$mode" in
  odometry)
    [[ $# == 0 || $# == 2 ]] || usage
    ;;
  stereo|lidar-grid|fusion)
    [[ $# == 1 ]] || usage
    motion="$(realpath "$1")"
    mounts=(--mount "type=bind,src=$motion,dst=/motion.txt,readonly")
    set -- /motion.txt
    ;;
  *) usage ;;
esac

docker run --rm --init --user "$(id -u):$(id -g)" \
  -e QT_QPA_PLATFORM=offscreen -e OPENBLAS_NUM_THREADS=1 -e OMP_NUM_THREADS=2 \
  --mount "type=bind,src=$root,dst=/workspace,readonly" \
  --mount "type=bind,src=$input,dst=/recording,readonly" \
  --mount "type=bind,src=$parent,dst=/experiment" \
  "${mounts[@]}" lidar-visual-slam:jazzy bash -c '
    set -euo pipefail
    output=$1
    mode=$2
    shift 2
    /workspace/build/ros/lidar_visual_slam "$mode" /recording "$output" "$@"
    if [[ $mode != odometry ]]; then
      rtabmap-export --opt 2 --map --output occupancy --output_dir "$output" "$output/map.db"
      test -s "$output/occupancy.pgm" && test -s "$output/occupancy.yaml"
    fi
  ' bash "/experiment/$(basename "$output")" "$mode" "$@"
