#!/usr/bin/env bash
set -euo pipefail

device="${1:-/dev/video0}"
duration="${2:-60}"
format="${3:-NV12}"

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
binary="$repo_root/build/host/v4l2_capture"
log_dir="$repo_root/logs"
timestamp="$(date +%Y%m%d-%H%M%S)"
csv_path="$log_dir/m1-$timestamp.csv"
log_path="$log_dir/m1-$timestamp.log"

if [[ ! -x "$binary" ]]; then
  echo "Missing $binary"
  echo "Build first with: ./scripts/build_host.sh"
  exit 1
fi

mkdir -p "$log_dir"

"$binary" \
  --device "$device" \
  --width 1920 \
  --height 1080 \
  --fps 30 \
  --buffers 4 \
  --duration "$duration" \
  --format "$format" \
  --csv "$csv_path" \
  --dump-first "$log_dir/first-$timestamp.raw" |
  tee "$log_path"

python3 "$repo_root/scripts/analyze_m1.py" "$csv_path"
echo "M1 artifacts: $log_dir"
