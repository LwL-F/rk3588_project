#!/usr/bin/env bash
set -euo pipefail

sudo apt-get update
sudo apt-get install -y \
  build-essential \
  cmake \
  ninja-build \
  git \
  pkg-config \
  gdb \
  clang-format \
  clang-tidy \
  v4l-utils \
  linux-tools-generic \
  python3 \
  python3-venv \
  python3-pip \
  gcc-aarch64-linux-gnu \
  g++-aarch64-linux-gnu \
  rsync \
  openssh-client

echo
echo "WSL development dependencies are ready."
echo "Keep the repository under the WSL filesystem (for example ~/src), not /mnt/c."

