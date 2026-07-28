#!/usr/bin/env bash
set -euo pipefail

cmake -S . -B build/host -G Ninja \
  -DCMAKE_BUILD_TYPE=RelWithDebInfo \
  -DBUILD_TESTING=ON
cmake --build build/host
ctest --test-dir build/host --output-on-failure
./build/host/ai_video_pipeline --frames 120 --fps 30

