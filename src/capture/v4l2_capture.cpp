#include <linux/videodev2.h>

#include <fcntl.h>
#include <poll.h>
#include <signal.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace {

using Clock = std::chrono::steady_clock;

std::atomic<bool> stop_requested{false};

extern "C" void handle_signal(int) {
    stop_requested.store(true);
}

[[noreturn]] void throw_errno(const std::string& operation) {
    const int error = errno;
    throw std::runtime_error(
        operation + ": " + std::string{std::strerror(error)} +
        " (errno=" + std::to_string(error) + ")");
}

int xioctl(int fd, unsigned long request, void* argument) {
    int result = 0;
    do {
        result = ::ioctl(fd, request, argument);
    } while (result == -1 && errno == EINTR);
    return result;
}

std::uint64_t parse_positive(std::string_view text, std::string_view name) {
    const std::string value{text};
    std::size_t consumed = 0;
    const auto result = std::stoull(value, &consumed);
    if (consumed != value.size() || result == 0) {
        throw std::invalid_argument(std::string{name} + " must be a positive integer");
    }
    return result;
}

std::string fourcc_to_string(std::uint32_t value) {
    std::string result(4, '\0');
    result[0] = static_cast<char>(value & 0xffU);
    result[1] = static_cast<char>((value >> 8U) & 0xffU);
    result[2] = static_cast<char>((value >> 16U) & 0xffU);
    result[3] = static_cast<char>((value >> 24U) & 0xffU);
    return result;
}

std::uint32_t parse_fourcc(std::string value) {
    if (value == "NV12M") {
        return V4L2_PIX_FMT_NV12M;
    }
    if (value.size() != 4) {
        throw std::invalid_argument(
            "--format must contain four characters, or be NV12M");
    }
    return v4l2_fourcc(
        static_cast<unsigned char>(value[0]),
        static_cast<unsigned char>(value[1]),
        static_cast<unsigned char>(value[2]),
        static_cast<unsigned char>(value[3]));
}

enum class ApiPreference {
    automatic,
    single_planar,
    multi_planar,
};

struct Options {
    std::string device{"/dev/video0"};
    std::uint32_t width{1920};
    std::uint32_t height{1080};
    std::uint32_t fps{30};
    std::uint32_t buffer_count{4};
    std::uint64_t duration_seconds{10};
    std::uint32_t pixel_format{V4L2_PIX_FMT_NV12};
    ApiPreference api{ApiPreference::automatic};
    std::string csv_path;
    std::string dump_first_path;
};

void print_help() {
    std::cout
        << "Usage: v4l2_capture [options]\n"
        << "  --device PATH       Video node (default: /dev/video0)\n"
        << "  --width N           Requested width (default: 1920)\n"
        << "  --height N          Requested height (default: 1080)\n"
        << "  --fps N             Requested frame rate (default: 30)\n"
        << "  --buffers N         MMAP buffer count (default: 4)\n"
        << "  --duration N        Capture duration in seconds (default: 10)\n"
        << "  --format FOURCC     NV12, NV12M, YUYV... (default: NV12)\n"
        << "  --api MODE          auto, single, or mplane (default: auto)\n"
        << "  --csv PATH          Write per-frame metadata CSV\n"
        << "  --dump-first PATH   Dump the first dequeued raw frame\n"
        << "  --help               Show this message\n";
}

Options parse_options(int argc, char** argv) {
    Options options;
    for (int i = 1; i < argc; ++i) {
        const std::string argument{argv[i]};
        auto next_value = [&]() -> std::string {
            if (i + 1 >= argc) {
                throw std::invalid_argument("missing value for " + argument);
            }
            return argv[++i];
        };

        if (argument == "--device") {
            options.device = next_value();
        } else if (argument == "--width") {
            options.width =
                static_cast<std::uint32_t>(parse_positive(next_value(), argument));
        } else if (argument == "--height") {
            options.height =
                static_cast<std::uint32_t>(parse_positive(next_value(), argument));
        } else if (argument == "--fps") {
            options.fps =
                static_cast<std::uint32_t>(parse_positive(next_value(), argument));
        } else if (argument == "--buffers") {
            options.buffer_count =
                static_cast<std::uint32_t>(parse_positive(next_value(), argument));
        } else if (argument == "--duration") {
            options.duration_seconds = parse_positive(next_value(), argument);
        } else if (argument == "--format") {
            options.pixel_format = parse_fourcc(next_value());
        } else if (argument == "--api") {
            const auto value = next_value();
            if (value == "auto") {
                options.api = ApiPreference::automatic;
            } else if (value == "single") {
                options.api = ApiPreference::single_planar;
            } else if (value == "mplane") {
                options.api = ApiPreference::multi_planar;
            } else {
                throw std::invalid_argument("--api must be auto, single, or mplane");
            }
        } else if (argument == "--csv") {
            options.csv_path = next_value();
        } else if (argument == "--dump-first") {
            options.dump_first_path = next_value();
        } else if (argument == "--help") {
            print_help();
            std::exit(EXIT_SUCCESS);
        } else {
            throw std::invalid_argument("unknown argument: " + argument);
        }
    }
    return options;
}

struct MappedPlane {
    void* address{MAP_FAILED};
    std::size_t length{};
};

struct MappedBuffer {
    std::vector<MappedPlane> planes;
};

struct FrameInfo {
    std::uint32_t sequence{};
    std::uint32_t flags{};
    std::uint64_t driver_timestamp_us{};
    std::size_t bytes_used{};
};

class V4l2MmapCapture {
public:
    explicit V4l2MmapCapture(const Options& options) : options_(options) {
        try {
            open_device();
            query_capabilities();
            configure_format();
            configure_frame_rate();
            allocate_and_map();
            queue_all();
            start();
        } catch (...) {
            cleanup();
            throw;
        }
    }

    V4l2MmapCapture(const V4l2MmapCapture&) = delete;
    V4l2MmapCapture& operator=(const V4l2MmapCapture&) = delete;

    ~V4l2MmapCapture() {
        cleanup();
    }

    void cleanup() noexcept {
        if (streaming_) {
            auto type = buffer_type_;
            static_cast<void>(xioctl(fd_, VIDIOC_STREAMOFF, &type));
            streaming_ = false;
        }
        for (auto& buffer : buffers_) {
            for (auto& plane : buffer.planes) {
                if (plane.address != MAP_FAILED) {
                    static_cast<void>(::munmap(plane.address, plane.length));
                    plane.address = MAP_FAILED;
                }
            }
        }
        buffers_.clear();
        if (fd_ >= 0) {
            static_cast<void>(::close(fd_));
            fd_ = -1;
        }
    }

    [[nodiscard]] bool wait_for_frame(int timeout_ms) const {
        pollfd descriptor{};
        descriptor.fd = fd_;
        descriptor.events = POLLIN | POLLPRI;

        int result = 0;
        do {
            result = ::poll(&descriptor, 1, timeout_ms);
        } while (result < 0 && errno == EINTR && !stop_requested.load());

        if (result < 0 && errno == EINTR && stop_requested.load()) {
            return false;
        }
        if (result < 0) {
            throw_errno("poll");
        }
        if (result == 0) {
            return false;
        }
        if ((descriptor.revents & (POLLERR | POLLHUP | POLLNVAL)) != 0) {
            throw std::runtime_error(
                "poll reported device error, revents=" +
                std::to_string(descriptor.revents));
        }
        return (descriptor.revents & (POLLIN | POLLPRI)) != 0;
    }

    std::optional<FrameInfo> dequeue_and_requeue(std::ostream* dump_stream) {
        v4l2_buffer buffer{};
        std::array<v4l2_plane, VIDEO_MAX_PLANES> planes{};
        prepare_buffer(buffer, planes);

        if (xioctl(fd_, VIDIOC_DQBUF, &buffer) < 0) {
            if (errno == EAGAIN) {
                return std::nullopt;
            }
            throw_errno("VIDIOC_DQBUF");
        }
        if (buffer.index >= buffers_.size()) {
            throw std::runtime_error("driver returned an invalid buffer index");
        }

        FrameInfo info;
        info.sequence = buffer.sequence;
        info.flags = buffer.flags;
        info.driver_timestamp_us =
            static_cast<std::uint64_t>(buffer.timestamp.tv_sec) * 1'000'000ULL +
            static_cast<std::uint64_t>(buffer.timestamp.tv_usec);

        const auto index = static_cast<std::size_t>(buffer.index);
        if (is_multi_planar()) {
            const auto used_planes =
                std::min<std::size_t>(buffer.length, buffers_[index].planes.size());
            for (std::size_t plane_index = 0; plane_index < used_planes; ++plane_index) {
                const auto bytes = std::min<std::size_t>(
                    planes[plane_index].bytesused,
                    buffers_[index].planes[plane_index].length);
                info.bytes_used += bytes;
                if (dump_stream != nullptr && bytes > 0) {
                    dump_stream->write(
                        static_cast<const char*>(
                            buffers_[index].planes[plane_index].address),
                        static_cast<std::streamsize>(bytes));
                }
            }
        } else {
            const auto bytes = std::min<std::size_t>(
                buffer.bytesused, buffers_[index].planes.front().length);
            info.bytes_used = bytes;
            if (dump_stream != nullptr && bytes > 0) {
                dump_stream->write(
                    static_cast<const char*>(buffers_[index].planes.front().address),
                    static_cast<std::streamsize>(bytes));
            }
        }

        if (xioctl(fd_, VIDIOC_QBUF, &buffer) < 0) {
            throw_errno("VIDIOC_QBUF");
        }
        return info;
    }

private:
    void open_device() {
        fd_ = ::open(options_.device.c_str(), O_RDWR | O_NONBLOCK | O_CLOEXEC);
        if (fd_ < 0) {
            throw_errno("open " + options_.device);
        }
    }

    void query_capabilities() {
        v4l2_capability capability{};
        if (xioctl(fd_, VIDIOC_QUERYCAP, &capability) < 0) {
            throw_errno("VIDIOC_QUERYCAP");
        }

        const std::uint32_t caps =
            (capability.capabilities & V4L2_CAP_DEVICE_CAPS) != 0U
                ? capability.device_caps
                : capability.capabilities;
        if ((caps & V4L2_CAP_STREAMING) == 0U) {
            throw std::runtime_error("device does not support streaming I/O");
        }

        const bool has_single = (caps & V4L2_CAP_VIDEO_CAPTURE) != 0U;
        const bool has_multi = (caps & V4L2_CAP_VIDEO_CAPTURE_MPLANE) != 0U;

        if (options_.api == ApiPreference::single_planar) {
            if (!has_single) {
                throw std::runtime_error("device does not support single-planar capture");
            }
            buffer_type_ = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        } else if (options_.api == ApiPreference::multi_planar) {
            if (!has_multi) {
                throw std::runtime_error("device does not support multi-planar capture");
            }
            buffer_type_ = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
        } else if (has_multi) {
            buffer_type_ = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
        } else if (has_single) {
            buffer_type_ = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        } else {
            throw std::runtime_error("device is not a V4L2 capture node");
        }

        std::cout
            << "device\n"
            << "  path:   " << options_.device << '\n'
            << "  driver: " << capability.driver << '\n'
            << "  card:   " << capability.card << '\n'
            << "  bus:    " << capability.bus_info << '\n'
            << "  API:    " << (is_multi_planar() ? "multi-planar" : "single-planar")
            << '\n';
    }

    void configure_format() {
        v4l2_format format{};
        format.type = buffer_type_;

        if (is_multi_planar()) {
            auto& pixel = format.fmt.pix_mp;
            pixel.width = options_.width;
            pixel.height = options_.height;
            pixel.pixelformat = options_.pixel_format;
            pixel.field = V4L2_FIELD_NONE;
        } else {
            auto& pixel = format.fmt.pix;
            pixel.width = options_.width;
            pixel.height = options_.height;
            pixel.pixelformat = options_.pixel_format;
            pixel.field = V4L2_FIELD_NONE;
        }

        if (xioctl(fd_, VIDIOC_S_FMT, &format) < 0) {
            throw_errno("VIDIOC_S_FMT");
        }

        if (is_multi_planar()) {
            const auto& pixel = format.fmt.pix_mp;
            width_ = pixel.width;
            height_ = pixel.height;
            pixel_format_ = pixel.pixelformat;
            plane_count_ = pixel.num_planes;
        } else {
            const auto& pixel = format.fmt.pix;
            width_ = pixel.width;
            height_ = pixel.height;
            pixel_format_ = pixel.pixelformat;
            plane_count_ = 1;
        }
        if (plane_count_ == 0 || plane_count_ > VIDEO_MAX_PLANES) {
            throw std::runtime_error("driver returned an invalid plane count");
        }

        std::cout
            << "negotiated format\n"
            << "  size:   " << width_ << 'x' << height_ << '\n'
            << "  fourcc: " << fourcc_to_string(pixel_format_) << '\n'
            << "  planes: " << plane_count_ << '\n';

        if (width_ != options_.width || height_ != options_.height ||
            pixel_format_ != options_.pixel_format) {
            std::cerr << "warning: driver adjusted the requested format\n";
        }
    }

    void configure_frame_rate() {
        v4l2_streamparm parameters{};
        parameters.type = buffer_type_;
        parameters.parm.capture.timeperframe.numerator = 1;
        parameters.parm.capture.timeperframe.denominator = options_.fps;

        if (xioctl(fd_, VIDIOC_S_PARM, &parameters) < 0) {
            std::cerr
                << "warning: VIDIOC_S_PARM failed: " << std::strerror(errno)
                << "; continuing with the driver frame rate\n";
            return;
        }

        const auto& interval = parameters.parm.capture.timeperframe;
        if (interval.numerator != 0U) {
            const double actual_fps =
                static_cast<double>(interval.denominator) /
                static_cast<double>(interval.numerator);
            std::cout << "  fps:    " << std::fixed << std::setprecision(3)
                      << actual_fps << '\n';
        }
    }

    void allocate_and_map() {
        v4l2_requestbuffers request{};
        request.count = options_.buffer_count;
        request.type = buffer_type_;
        request.memory = V4L2_MEMORY_MMAP;

        if (xioctl(fd_, VIDIOC_REQBUFS, &request) < 0) {
            throw_errno("VIDIOC_REQBUFS");
        }
        if (request.count < 2U) {
            throw std::runtime_error("driver allocated fewer than two MMAP buffers");
        }

        buffers_.resize(request.count);
        for (std::uint32_t index = 0; index < request.count; ++index) {
            v4l2_buffer buffer{};
            std::array<v4l2_plane, VIDEO_MAX_PLANES> planes{};
            prepare_buffer(buffer, planes);
            buffer.index = index;

            if (xioctl(fd_, VIDIOC_QUERYBUF, &buffer) < 0) {
                throw_errno("VIDIOC_QUERYBUF");
            }

            auto& mapped = buffers_[index];
            if (is_multi_planar()) {
                if (buffer.length < plane_count_) {
                    throw std::runtime_error("driver returned too few buffer planes");
                }
                mapped.planes.resize(plane_count_);
                for (std::size_t plane_index = 0; plane_index < plane_count_;
                     ++plane_index) {
                    map_plane(
                        mapped.planes[plane_index],
                        planes[plane_index].length,
                        static_cast<off_t>(planes[plane_index].m.mem_offset));
                }
            } else {
                mapped.planes.resize(1);
                map_plane(
                    mapped.planes.front(),
                    buffer.length,
                    static_cast<off_t>(buffer.m.offset));
            }
        }
        std::cout << "  buffers:" << buffers_.size() << " MMAP buffers\n";
    }

    void map_plane(MappedPlane& plane, std::size_t length, off_t offset) {
        plane.length = length;
        plane.address =
            ::mmap(nullptr, length, PROT_READ | PROT_WRITE, MAP_SHARED, fd_, offset);
        if (plane.address == MAP_FAILED) {
            throw_errno("mmap");
        }
    }

    void prepare_buffer(
        v4l2_buffer& buffer,
        std::array<v4l2_plane, VIDEO_MAX_PLANES>& planes) const {
        buffer = {};
        planes = {};
        buffer.type = buffer_type_;
        buffer.memory = V4L2_MEMORY_MMAP;
        if (is_multi_planar()) {
            buffer.m.planes = planes.data();
            buffer.length =
                static_cast<decltype(buffer.length)>(plane_count_);
        }
    }

    void queue_all() {
        for (std::uint32_t index = 0;
             index < static_cast<std::uint32_t>(buffers_.size());
             ++index) {
            v4l2_buffer buffer{};
            std::array<v4l2_plane, VIDEO_MAX_PLANES> planes{};
            prepare_buffer(buffer, planes);
            buffer.index = index;
            if (is_multi_planar()) {
                for (std::size_t plane_index = 0; plane_index < plane_count_;
                     ++plane_index) {
                    planes[plane_index].length =
                        static_cast<std::uint32_t>(
                            buffers_[index].planes[plane_index].length);
                }
            }
            if (xioctl(fd_, VIDIOC_QBUF, &buffer) < 0) {
                throw_errno("VIDIOC_QBUF");
            }
        }
    }

    void start() {
        auto type = buffer_type_;
        if (xioctl(fd_, VIDIOC_STREAMON, &type) < 0) {
            throw_errno("VIDIOC_STREAMON");
        }
        streaming_ = true;
    }

    [[nodiscard]] bool is_multi_planar() const {
        return buffer_type_ == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    }

    const Options& options_;
    int fd_{-1};
    v4l2_buf_type buffer_type_{V4L2_BUF_TYPE_VIDEO_CAPTURE};
    std::uint32_t width_{};
    std::uint32_t height_{};
    std::uint32_t pixel_format_{};
    std::size_t plane_count_{};
    std::vector<MappedBuffer> buffers_;
    bool streaming_{false};
};

struct Statistics {
    std::uint64_t received{};
    std::uint64_t dropped{};
    std::uint64_t error_frames{};
    std::uint64_t timeouts{};
    std::optional<std::uint32_t> previous_sequence;
};

void update_sequence_statistics(Statistics& statistics, std::uint32_t sequence) {
    if (statistics.previous_sequence.has_value()) {
        const auto previous = *statistics.previous_sequence;
        if (sequence > previous + 1U) {
            statistics.dropped +=
                static_cast<std::uint64_t>(sequence - previous - 1U);
        }
    }
    statistics.previous_sequence = sequence;
    ++statistics.received;
}

void print_final_statistics(const Statistics& statistics, double elapsed_seconds) {
    const auto expected = statistics.received + statistics.dropped;
    const double drop_rate =
        expected > 0
            ? static_cast<double>(statistics.dropped) /
                  static_cast<double>(expected) * 100.0
            : 0.0;
    const double fps =
        elapsed_seconds > 0.0
            ? static_cast<double>(statistics.received) / elapsed_seconds
            : 0.0;

    std::cout
        << "\nM1 capture summary\n"
        << "  received:  " << statistics.received << '\n'
        << "  dropped:   " << statistics.dropped << '\n'
        << "  errors:    " << statistics.error_frames << '\n'
        << "  timeouts:  " << statistics.timeouts << '\n'
        << std::fixed << std::setprecision(3)
        << "  elapsed:   " << elapsed_seconds << " s\n"
        << "  average:   " << fps << " FPS\n"
        << "  drop rate: " << drop_rate << " %\n";
}

int run(const Options& options) {
    std::ofstream csv;
    if (!options.csv_path.empty()) {
        csv.open(options.csv_path, std::ios::out | std::ios::trunc);
        if (!csv) {
            throw std::runtime_error("cannot open CSV output: " + options.csv_path);
        }
        csv << "elapsed_us,sequence,driver_timestamp_us,bytesused,flags,error\n";
    }

    std::ofstream first_frame;
    bool should_dump = !options.dump_first_path.empty();
    if (should_dump) {
        first_frame.open(
            options.dump_first_path,
            std::ios::out | std::ios::binary | std::ios::trunc);
        if (!first_frame) {
            throw std::runtime_error(
                "cannot open first-frame output: " + options.dump_first_path);
        }
    }

    V4l2MmapCapture capture{options};
    Statistics statistics;
    const auto started_at = Clock::now();
    auto report_at = started_at;
    std::uint64_t report_frames = 0;

    while (!stop_requested.load()) {
        const auto now = Clock::now();
        const auto elapsed = std::chrono::duration<double>(now - started_at);
        if (elapsed.count() >= static_cast<double>(options.duration_seconds)) {
            break;
        }

        if (!capture.wait_for_frame(2000)) {
            if (stop_requested.load()) {
                break;
            }
            ++statistics.timeouts;
            std::cerr << "warning: frame timeout (" << statistics.timeouts << ")\n";
            continue;
        }

        std::ostream* dump_stream = should_dump ? &first_frame : nullptr;
        const auto frame = capture.dequeue_and_requeue(dump_stream);
        if (!frame.has_value()) {
            continue;
        }
        if (should_dump) {
            first_frame.flush();
            if (!first_frame) {
                throw std::runtime_error("failed while writing the first raw frame");
            }
            should_dump = false;
            std::cout << "first frame written to " << options.dump_first_path << '\n';
        }

        update_sequence_statistics(statistics, frame->sequence);
        const bool frame_has_error =
            (frame->flags & V4L2_BUF_FLAG_ERROR) != 0U;
        if (frame_has_error) {
            ++statistics.error_frames;
        }
        const auto frame_time = Clock::now();
        const auto elapsed_us =
            std::chrono::duration_cast<std::chrono::microseconds>(
                frame_time - started_at)
                .count();
        if (csv) {
            csv << elapsed_us << ',' << frame->sequence << ','
                << frame->driver_timestamp_us << ',' << frame->bytes_used << ','
                << frame->flags << ',' << (frame_has_error ? 1 : 0) << '\n';
        }

        const auto report_elapsed =
            std::chrono::duration<double>(frame_time - report_at).count();
        if (report_elapsed >= 1.0) {
            const auto window_frames = statistics.received - report_frames;
            const double window_fps =
                static_cast<double>(window_frames) / report_elapsed;
            std::cout
                << "frames=" << statistics.received
                << " dropped=" << statistics.dropped
                << " errors=" << statistics.error_frames
                << std::fixed << std::setprecision(2)
                << " window_fps=" << window_fps << '\n';
            report_at = frame_time;
            report_frames = statistics.received;
        }
    }

    const double elapsed_seconds =
        std::chrono::duration<double>(Clock::now() - started_at).count();
    print_final_statistics(statistics, elapsed_seconds);
    return statistics.received > 0 ? EXIT_SUCCESS : EXIT_FAILURE;
}

}  // namespace

int main(int argc, char** argv) {
    try {
        ::signal(SIGINT, handle_signal);
        ::signal(SIGTERM, handle_signal);
        return run(parse_options(argc, argv));
    } catch (const std::exception& error) {
        std::cerr << "error: " << error.what() << '\n';
        return EXIT_FAILURE;
    }
}
