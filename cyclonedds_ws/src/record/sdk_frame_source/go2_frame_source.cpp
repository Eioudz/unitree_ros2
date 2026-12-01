#include <unitree/robot/channel/channel_factory.hpp>
#include <unitree/robot/go2/video/video_client.hpp>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <string>
#include <thread>
#include <vector>

#include <signal.h>

namespace {
std::atomic<bool> running{true};

void stop(int) {
    running.store(false);
}

bool write_all(const char* data, std::size_t size) {
    std::cout.write(data, static_cast<std::streamsize>(size));
    return static_cast<bool>(std::cout);
}
}  // namespace

int main(int argc, char** argv) {
    const int domain_id = argc > 1 ? std::atoi(argv[1]) : 0;
    const std::string interface = argc > 2 ? argv[2] : "";
    const float timeout = argc > 3 ? std::strtof(argv[3], nullptr) : 2.0F;
    const float interval = argc > 4 ? std::strtof(argv[4], nullptr) : 0.0F;
    if (domain_id < 0 || domain_id > 232 || timeout <= 0.0F || interval < 0.0F) {
        std::cerr << "Usage: go2_frame_source [domain_id=0] [interface] "
                     "[request_timeout_s=2] [interval_s=0]\n";
        return 2;
    }

    signal(SIGINT, stop);
    signal(SIGTERM, stop);
    signal(SIGPIPE, SIG_IGN);
    std::cin.tie(nullptr);

    unitree::robot::ChannelFactory::Instance()->Init(domain_id, interface);
    unitree::robot::go2::VideoClient client;
    client.SetTimeout(timeout);
    client.Init();
    std::cerr << "Go2 frame source ready (domain=" << domain_id
              << ", interface=" << (interface.empty() ? "auto" : interface) << ")\n";

    std::vector<uint8_t> jpeg;
    auto next_request = std::chrono::steady_clock::now();
    while (running.load()) {
        jpeg.clear();
        const int result = client.GetImageSample(jpeg);
        if (!running.load()) {
            break;
        }
        if (result == 0 && jpeg.size() >= 4 && jpeg[0] == 0xff && jpeg[1] == 0xd8 &&
            jpeg[jpeg.size() - 2] == 0xff && jpeg[jpeg.size() - 1] == 0xd9 &&
            jpeg.size() <= UINT32_MAX) {
            // Frames, not a raw JPEG byte stream: one size prefix per complete image.
            const uint32_t size = static_cast<uint32_t>(jpeg.size());
            char header[4];
            std::memcpy(header, &size, sizeof(size));
            if (!write_all(header, sizeof(header)) ||
                !write_all(reinterpret_cast<const char*>(jpeg.data()), jpeg.size())) {
                break;
            }
            std::cout.flush();
            if (!std::cout) {
                break;
            }
        } else {
            std::cerr << "GetImageSample failed (code=" << result
                      << ", bytes=" << jpeg.size() << ")\n";
            std::cerr.flush();
        }
        next_request += std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            std::chrono::duration<float>(interval));
        const auto now = std::chrono::steady_clock::now();
        if (next_request > now) {
            std::this_thread::sleep_until(next_request);
        } else {
            next_request = now;
        }
    }
    std::cerr << "Go2 frame source stopped\n";
    return 0;
}
