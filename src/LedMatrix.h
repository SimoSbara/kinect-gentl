// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <condition_variable>
#include <mutex>
#include <thread>

namespace kinect {

// On an Arduino UNO Q shows "3D" on the LED matrix as long as the object lives.
// The matrix belongs to the microcontroller, which needs the sketch in
// unoq/led_matrix. Without it, or on other computers, nothing happens.
class LedMatrix {
public:
    LedMatrix();
    ~LedMatrix();
    LedMatrix(const LedMatrix&) = delete;
    LedMatrix& operator=(const LedMatrix&) = delete;

private:
    void run() noexcept;

    std::mutex mutex_;
    std::condition_variable stopped_;
    bool stop_ = false;
    std::thread thread_;
};

}  // namespace kinect
