// SPDX-License-Identifier: Apache-2.0
#include "LedMatrix.h"

#ifdef __linux__

#include <chrono>
#include <cstddef>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <iterator>
#include <string>

#include <sys/socket.h>
#include <sys/time.h>
#include <sys/un.h>
#include <unistd.h>

namespace kinect {
namespace {

// The service that connects the programs on Linux to the microcontroller.
constexpr char kRouter[] = "/var/run/arduino-router.sock";
constexpr std::chrono::seconds kPeriod{2};  // the sketch waits for 7 seconds

bool isUnoQ() {
    std::ifstream file("/proc/device-tree/compatible", std::ios::binary);
    const std::string names{std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>()};
    return names.find("arduino,imola") != std::string::npos;
}

// Calls show_3d(on) with MessagePack-RPC. Returns false if nobody answers it.
bool show(bool on) {
    const int fd = socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0);
    if (fd < 0) return false;
    const timeval timeout{1, 0};
    setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
    setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &timeout, sizeof(timeout));
    sockaddr_un address{};
    address.sun_family = AF_UNIX;
    std::memcpy(address.sun_path, kRouter, sizeof(kRouter));

    // [request = 0, id = 1, "show_3d", [on]]
    const unsigned char request[] = {0x94, 0,   1,   0xa7, 's', 'h', 'o',
                                     'w',  '_', '3', 'd',  0x91, static_cast<unsigned char>(on ? 0xc3 : 0xc2)};
    // [response = 1, id = 1, error = nil, ...]
    const unsigned char expected[] = {0x94, 1, 1, 0xc0};
    unsigned char reply[sizeof(expected)];
    std::size_t received = 0;
    if (connect(fd, reinterpret_cast<const sockaddr*>(&address), sizeof(address)) == 0 &&
        send(fd, request, sizeof(request), MSG_NOSIGNAL) == static_cast<ssize_t>(sizeof(request))) {
        while (received < sizeof(reply)) {
            const ssize_t count = recv(fd, reply + received, sizeof(reply) - received, 0);
            if (count <= 0) break;
            received += static_cast<std::size_t>(count);
        }
    }
    close(fd);
    return received == sizeof(reply) && std::memcmp(reply, expected, sizeof(reply)) == 0;
}

}  // namespace

LedMatrix::LedMatrix() {
    if (isUnoQ()) thread_ = std::thread(&LedMatrix::run, this);
}

LedMatrix::~LedMatrix() {
    if (!thread_.joinable()) return;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        stop_ = true;
    }
    stopped_.notify_all();
    thread_.join();
}

void LedMatrix::run() noexcept {
    bool warned = false;
    std::unique_lock<std::mutex> lock(mutex_);
    while (!stop_) {
        lock.unlock();
        if (!show(true) && !warned) {
            std::fprintf(stderr, "the LED matrix does not answer: is unoq/led_matrix loaded?\n");
            warned = true;
        }
        lock.lock();
        stopped_.wait_for(lock, kPeriod, [this] { return stop_; });
    }
    lock.unlock();
    show(false);
}

}  // namespace kinect

#else

namespace kinect {

LedMatrix::LedMatrix() = default;
LedMatrix::~LedMatrix() = default;

}  // namespace kinect

#endif
