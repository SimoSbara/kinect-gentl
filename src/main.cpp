// SPDX-License-Identifier: Apache-2.0
//
// Publishes a Kinect v2 over TCP for the GenTL producer:
//     kinect_server [--cpu] [address] [port]
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <memory>
#include <thread>

#include <libfreenect2/logger.h>

#include "KinectBackend.h"
#include "net/DeviceServer.h"

namespace {
volatile std::sig_atomic_t g_stop = 0;
void onSignal(int) { g_stop = 1; }
}  // namespace

int main(int argc, char** argv) {
    const char* program = argv[0];
    const bool useCpu = argc > 1 && std::strcmp(argv[1], "--cpu") == 0;
    if (useCpu) {
        --argc;
        ++argv;
    }
    const char* host = argc > 1 ? argv[1] : "127.0.0.1";
    char* end = nullptr;
    const long port = argc > 2 ? std::strtol(argv[2], &end, 10) : rgbd::net::kDefaultPort;
    if (argc > 3 || host[0] == '-' || port < 0 || port > 65535 || (end && (end == argv[2] || *end))) {
        std::fprintf(stderr, "usage: %s [--cpu] [address] [port]\n", program);
        return 2;
    }
    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);
    // Errors only, unless LIBFREENECT2_LOGGER_LEVEL asks for more.
    auto level = libfreenect2::Logger::getDefaultLevel();
    if (level == libfreenect2::Logger::Info) level = libfreenect2::Logger::Warning;
    libfreenect2::setGlobalLogger(libfreenect2::createConsoleLogger(level));
    try {
        rgbd::net::DeviceServer server(std::make_shared<kinect::KinectBackend>(useCpu), host,
                                       static_cast<std::uint16_t>(port));
        std::printf("listening on %s port %u\n", host, static_cast<unsigned>(server.port()));
        std::fflush(stdout);
        while (!g_stop) std::this_thread::sleep_for(std::chrono::milliseconds(100));
    } catch (const std::exception& error) {
        std::fprintf(stderr, "%s\n", error.what());
        return 1;
    }
    return 0;
}
