// SPDX-License-Identifier: Apache-2.0
//
// Publishes a Kinect v2 over TCP for the GenTL producer:
//     kinect_server [--cpu | --threads N] [address] [port]
// --threads is for the builds with KINECT_NEON, --cpu for the others.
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
#include "KinectDevice.h"
#include "LedMatrix.h"
#include "UsbTransfers.h"
#include "net/DeviceServer.h"

namespace {
volatile std::sig_atomic_t g_stop = 0;
void onSignal(int) { g_stop = 1; }

#ifdef KINECT_NEON
constexpr char kOptions[] = "[--threads 1..16]";
#else
constexpr char kOptions[] = "[--cpu]";
#endif

// Removes the option from the arguments, if there is one. Returns false if it
// is not valid.
bool readOption(int& argc, char**& argv, kinect::Processing& processing) {
#ifdef KINECT_NEON
    if (argc < 2 || std::strcmp(argv[1], "--threads") != 0) return true;
    char* end = nullptr;
    const long threads = argc > 2 ? std::strtol(argv[2], &end, 10) : 0;
    if (threads < 1 || threads > 16 || *end) return false;
    processing.threads = static_cast<unsigned>(threads);
    argc -= 2;
    argv += 2;
#else
    if (argc < 2 || std::strcmp(argv[1], "--cpu") != 0) return true;
    processing.useCpu = true;
    --argc;
    ++argv;
#endif
    return true;
}
}  // namespace

int main(int argc, char** argv) {
    const char* program = argv[0];
    kinect::Processing processing;
    const bool validOption = readOption(argc, argv, processing);
    const char* host = argc > 1 ? argv[1] : "127.0.0.1";
    char* end = nullptr;
    const long port = argc > 2 ? std::strtol(argv[2], &end, 10) : rgbd::net::kDefaultPort;
    if (!validOption || argc > 3 || host[0] == '-' || port < 0 || port > 65535 ||
        (end && (end == argv[2] || *end))) {
        std::fprintf(stderr, "usage: %s %s [address] [port]\n", program, kOptions);
        return 2;
    }
    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);
    kinect::useLargeUsbTransfers();
    // Errors only, unless LIBFREENECT2_LOGGER_LEVEL asks for more.
    auto level = libfreenect2::Logger::getDefaultLevel();
    if (level == libfreenect2::Logger::Info) level = libfreenect2::Logger::Warning;
    libfreenect2::setGlobalLogger(libfreenect2::createConsoleLogger(level));
    try {
        const auto backend = std::make_shared<kinect::KinectBackend>(processing);
        const kinect::LedMatrix ledMatrix([backend] { return backend->isConnected(); });
        for (int tries = 0; backend->discover(std::chrono::milliseconds(200)).empty(); ++tries) {
            if (g_stop) return 0;
            if (tries == 25) std::fprintf(stderr, "waiting for the Kinect\n");
        }
        rgbd::net::DeviceServer server(backend, host, static_cast<std::uint16_t>(port));
        std::printf("listening on %s port %u\n", host, static_cast<unsigned>(server.port()));
        std::fflush(stdout);
        while (!g_stop) std::this_thread::sleep_for(std::chrono::milliseconds(100));
    } catch (const std::exception& error) {
        std::fprintf(stderr, "%s\n", error.what());
        return 1;
    }
    return 0;
}
