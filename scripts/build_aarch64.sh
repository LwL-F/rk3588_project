#!/usr/bin/env bash
set -euo pipefail

cmake -S . -B build/aarch64 -G Ninja \
  -DCMAKE_BUILD_TYPE=Release \
  -DBUILD_TESTING=OFF \
  -DCMAKE_TOOLCHAIN_FILE=cmake/toolchains/aarch64-linux-gnu.cmake
cmake --build build/aarch64
file build/aarch64/ai_video_pipeline
if [[ -f build/aarch64/v4l2_capture ]]; then
  file build/aarch64/v4l2_capture
fi
