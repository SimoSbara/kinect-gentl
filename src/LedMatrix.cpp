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
#include <utility>

#include <sys/socket.h>
#include <sys/time.h>
#include <sys/un.h>
#include <unistd.h>

namespace kinect {
namespace {

// The service that connects the programs on Linux to the microcontroller.
constexpr char kRouter[] = "/var/run/arduino-router.sock";
constexpr std::chrono::seconds kPeriod{2};  // the sketch waits for 7 seconds
constexpr std::chrono::milliseconds kCheckTime{250};
// Nothing is shown before, unless the Kinect is found: it needs a moment.
constexpr std::chrono::seconds kStartTime{5};
// When the board starts, the microcontroller can be ready after the server.
constexpr int kFailuresBeforeWarning = 10;

enum class State : unsigned char { Off = 0, Ready = 1, Missing = 2 };  // as in the sketch

bool isUnoQ() {
    std::ifstream file("/proc/device-tree/compatible", std::ios::binary);
    const std::string names{std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>()};
    return names.find("arduino,imola") != std::string::npos;
}

// Calls camera_state(state) with MessagePack-RPC. Returns false if nobody answers it.
bool show(State state) {
    const int fd = socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0);
    if (fd < 0) return false;
    const timeval timeout{1, 0};
    setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
    setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &timeout, sizeof(timeout));
    sockaddr_un address{};
    address.sun_family = AF_UNIX;
    std::memcpy(address.sun_path, kRouter, sizeof(kRouter));

    // [request = 0, id = 1, "camera_state", [state]]
    const unsigned char request[] = {0x94, 0,   1,   0xac, 'c', 'a', 'm', 'e', 'r', 'a',
                                     '_',  's', 't', 'a',  't', 'e', 0x91, static_cast<unsigned char>(state)};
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

LedMatrix::LedMatrix(std::function<bool()> isConnected) : isConnected_(std::move(isConnected)) {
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
    using Clock = std::chrono::steady_clock;
    const Clock::time_point start = Clock::now();
    Clock::time_point lastCall{};
    State shown = State::Off;
    int failures = 0;  // -1 once it has answered or the warning was given
    std::unique_lock<std::mutex> lock(mutex_);
    while (!stop_) {
        lock.unlock();
        const Clock::time_point now = Clock::now();
        State state = isConnected_() ? State::Ready : State::Missing;
        if (state == State::Missing && shown == State::Off && now - start < kStartTime)
            state = State::Off;
        if (state != shown || (state != State::Off && now - lastCall >= kPeriod)) {
            shown = state;
            lastCall = now;
            if (show(state)) {
                failures = -1;
            } else if (failures >= 0 && ++failures == kFailuresBeforeWarning) {
                std::fprintf(stderr, "the LED matrix does not answer: is unoq/led_matrix loaded?\n");
                failures = -1;
            }
        }
        lock.lock();
        stopped_.wait_for(lock, kCheckTime, [this] { return stop_; });
    }
    lock.unlock();
    show(State::Off);
}

}  // namespace kinect

#else

namespace kinect {

LedMatrix::LedMatrix(std::function<bool()>) {}
LedMatrix::~LedMatrix() = default;

}  // namespace kinect

#endif
