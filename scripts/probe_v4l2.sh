#!/usr/bin/env bash
set -euo pipefail

if ! command -v v4l2-ctl >/dev/null 2>&1; then
  echo "v4l2-ctl is missing. Install it with: sudo apt install v4l-utils"
  exit 1
fi

echo "== V4L2 devices =="
v4l2-ctl --list-devices

echo
echo "== Media devices =="
ls -l /dev/media* 2>/dev/null || true

if command -v media-ctl >/dev/null 2>&1; then
  for media_device in /dev/media*; do
    [[ -e "$media_device" ]] || continue
    echo
    echo "== Topology: $media_device =="
    media-ctl -d "$media_device" -p 2>/dev/null || true
  done
fi

for video_device in /dev/video*; do
  [[ -e "$video_device" ]] || continue
  echo
  echo "== Node: $video_device =="
  v4l2-ctl -d "$video_device" --all 2>/dev/null |
    sed -n '1,45p' || true
  echo "-- formats --"
  v4l2-ctl -d "$video_device" --list-formats-ext 2>/dev/null || true
done

