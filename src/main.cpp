#include "avpipe/blocking_queue.hpp"
#include "avpipe/frame.hpp"

#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <exception>
#include <functional>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>
#include <thread>

namespace {

using avpipe::BlockingQueue;
using avpipe::Detection;
using avpipe::Frame;
using avpipe::PixelFormat;
using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;

struct Options {
    std::uint64_t frames{120};
    unsigned int fps{30};
    std::size_t queue_capacity{4};
};

std::uint64_t parse_positive(const char* text, const char* name) {
    const std::string value{text};
    std::size_t consumed = 0;
    const auto result = std::stoull(value, &consumed);
    if (consumed != value.size() || result == 0) {
        throw std::invalid_argument(std::string{name} + " must be a positive integer");
    }
    return result;
}

Options parse_options(int argc, char** argv) {
    Options options;
    for (int i = 1; i < argc; ++i) {
        const std::string argument{argv[i]};
        if (argument == "--frames" && i + 1 < argc) {
            options.frames = parse_positive(argv[++i], "--frames");
        } else if (argument == "--fps" && i + 1 < argc) {
            options.fps = static_cast<unsigned int>(parse_positive(argv[++i], "--fps"));
        } else if (argument == "--queue-capacity" && i + 1 < argc) {
            options.queue_capacity =
                static_cast<std::size_t>(parse_positive(argv[++i], "--queue-capacity"));
        } else if (argument == "--help") {
            std::cout
                << "Usage: ai_video_pipeline [--frames N] [--fps N] "
                   "[--queue-capacity N]\n";
            std::exit(EXIT_SUCCESS);
        } else {
            throw std::invalid_argument("unknown or incomplete argument: " + argument);
        }
    }
    return options;
}

void capture_loop(
    const Options& options,
    BlockingQueue<Frame>& output,
    std::atomic<std::uint64_t>& captured) {
    const auto period =
        std::chrono::duration<double>{1.0 / static_cast<double>(options.fps)};
    auto deadline = Clock::now();

    for (std::uint64_t sequence = 0; sequence < options.frames; ++sequence) {
        deadline += std::chrono::duration_cast<Clock::duration>(period);

        Frame frame;
        frame.sequence = sequence;
        frame.width = 1920;
        frame.height = 1080;
        frame.format = PixelFormat::nv12;
        frame.captured_at = Clock::now();

        if (!output.push(std::move(frame))) {
            break;
        }
        ++captured;
        std::this_thread::sleep_until(deadline);
    }
    output.close();
}

void preprocess_loop(
    BlockingQueue<Frame>& input,
    BlockingQueue<Frame>& output,
    std::atomic<std::uint64_t>& preprocessed) {
    while (auto frame = input.pop()) {
        // Mock for RGA: NV12 1920x1080 -> RGB888 640x640 letterbox.
        std::this_thread::sleep_for(2ms);
        frame->width = 640;
        frame->height = 640;
        frame->format = PixelFormat::rgb888;

        if (!output.push(std::move(*frame))) {
            break;
        }
        ++preprocessed;
    }
    output.close();
}

void inference_loop(
    BlockingQueue<Frame>& input,
    BlockingQueue<Frame>& output,
    std::atomic<std::uint64_t>& inferred) {
    while (auto frame = input.pop()) {
        // Mock for RKNN Runtime + decode + NMS.
        std::this_thread::sleep_for(10ms);
        frame->detections.push_back(Detection{
            0,
            0.91F,
            0.25F,
            0.20F,
            0.30F,
            0.55F,
        });

        if (!output.push(std::move(*frame))) {
            break;
        }
        ++inferred;
    }
    output.close();
}

void sink_loop(
    BlockingQueue<Frame>& input,
    std::atomic<std::uint64_t>& emitted,
    std::atomic<std::uint64_t>& latency_total_us,
    std::atomic<std::uint64_t>& latency_max_us) {
    while (auto frame = input.pop()) {
        // Mock for MPP H.264/H.265 encode + TCP/RTSP transport.
        std::this_thread::sleep_for(4ms);
        const auto latency = std::chrono::duration_cast<std::chrono::microseconds>(
            Clock::now() - frame->captured_at);
        const auto latency_us = static_cast<std::uint64_t>(latency.count());
        latency_total_us.fetch_add(latency_us);

        auto observed = latency_max_us.load();
        while (observed < latency_us &&
               !latency_max_us.compare_exchange_weak(observed, latency_us)) {
        }
        ++emitted;
    }
}

}  // namespace

int main(int argc, char** argv) {
    try {
        const auto options = parse_options(argc, argv);

        BlockingQueue<Frame> capture_to_preprocess{options.queue_capacity};
        BlockingQueue<Frame> preprocess_to_inference{options.queue_capacity};
        BlockingQueue<Frame> inference_to_sink{options.queue_capacity};

        std::atomic<std::uint64_t> captured{0};
        std::atomic<std::uint64_t> preprocessed{0};
        std::atomic<std::uint64_t> inferred{0};
        std::atomic<std::uint64_t> emitted{0};
        std::atomic<std::uint64_t> latency_total_us{0};
        std::atomic<std::uint64_t> latency_max_us{0};

        const auto started_at = Clock::now();
        std::thread capture{
            capture_loop,
            std::cref(options),
            std::ref(capture_to_preprocess),
            std::ref(captured),
        };
        std::thread preprocess{
            preprocess_loop,
            std::ref(capture_to_preprocess),
            std::ref(preprocess_to_inference),
            std::ref(preprocessed),
        };
        std::thread inference{
            inference_loop,
            std::ref(preprocess_to_inference),
            std::ref(inference_to_sink),
            std::ref(inferred),
        };
        std::thread sink{
            sink_loop,
            std::ref(inference_to_sink),
            std::ref(emitted),
            std::ref(latency_total_us),
            std::ref(latency_max_us),
        };

        capture.join();
        preprocess.join();
        inference.join();
        sink.join();

        const auto elapsed =
            std::chrono::duration<double>(Clock::now() - started_at).count();
        const auto completed = emitted.load();
        const double throughput =
            elapsed > 0.0 ? static_cast<double>(completed) / elapsed : 0.0;
        const double average_latency_ms =
            completed > 0
                ? static_cast<double>(latency_total_us.load()) /
                      static_cast<double>(completed) / 1000.0
                : 0.0;

        std::cout << "pipeline completed\n"
                  << "  captured:    " << captured.load() << '\n'
                  << "  preprocessed:" << preprocessed.load() << '\n'
                  << "  inferred:    " << inferred.load() << '\n'
                  << "  emitted:     " << completed << '\n'
                  << std::fixed << std::setprecision(2)
                  << "  throughput:  " << throughput << " FPS\n"
                  << "  avg latency: " << average_latency_ms << " ms\n"
                  << "  max latency: "
                  << static_cast<double>(latency_max_us.load()) / 1000.0
                  << " ms\n";

        return completed == options.frames ? EXIT_SUCCESS : EXIT_FAILURE;
    } catch (const std::exception& error) {
        std::cerr << "error: " << error.what() << '\n';
        return EXIT_FAILURE;
    }
}
