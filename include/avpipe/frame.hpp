#pragma once

#include <chrono>
#include <cstdint>
#include <vector>

namespace avpipe {

enum class PixelFormat {
    nv12,
    rgb888,
};

struct Detection {
    int class_id{};
    float confidence{};
    float x{};
    float y{};
    float width{};
    float height{};
};

struct Frame {
    std::uint64_t sequence{};
    int width{};
    int height{};
    PixelFormat format{PixelFormat::nv12};
    int dma_buf_fd{-1};
    std::chrono::steady_clock::time_point captured_at{};
    std::vector<Detection> detections;
};

}  // namespace avpipe

