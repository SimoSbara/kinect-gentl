// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <condition_variable>
#include <functional>
#include <mutex>
#include <thread>

namespace kinect {

// Shows on the LED matrix of an Arduino UNO Q whether the Kinect is connected, as
// long as the object lives: "3D" if it is, "KO" if not. The matrix belongs to the
// microcontroller, which needs the sketch in unoq/led_matrix. Without it, or on
// other computers, nothing happens.
class LedMatrix {
public:
    explicit LedMatrix(std::function<bool()> isConnected);
    ~LedMatrix();
    LedMatrix(const LedMatrix&) = delete;
    LedMatrix& operator=(const LedMatrix&) = delete;

private:
    void run() noexcept;

    const std::function<bool()> isConnected_;
    std::mutex mutex_;
    std::condition_variable stopped_;
    bool stop_ = false;
    std::thread thread_;
};

}  // namespace kinect
