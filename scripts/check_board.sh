#!/usr/bin/env bash
set -euo pipefail

echo "== machine =="
uname -a
uname -m

echo "== video devices =="
ls -l /dev/video* 2>/dev/null || true
command -v v4l2-ctl >/dev/null && v4l2-ctl --list-devices || true

echo "== Rockchip devices =="
ls -l /dev/rga /dev/dri /dev/mpp_service /dev/rknpu 2>/dev/null || true

echo "== loaded modules =="
lsmod | grep -E 'rga|rknpu|rockchip|v4l2' || true

echo "== RKNN runtime =="
ldconfig -p 2>/dev/null | grep rknn || true

echo "== RGA driver version =="
cat /sys/kernel/debug/rkrga/driver_version 2>/dev/null ||
  cat /proc/rkrga/driver_version 2>/dev/null ||
  true

