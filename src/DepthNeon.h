// SPDX-License-Identifier: Apache-2.0
//
// The algorithm and its constants come from libfreenect2, rewritten and changed:
// Copyright (c) 2014 individual OpenKinect contributors, see
// third_party/libfreenect2/CONTRIB. Used under the Apache License 2.0.
#pragma once

#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <thread>
#include <vector>

namespace kinect {

// Depth and infrared from the raw images of the sensor, on the CPU with NEON.
//
// The sensor measures the phase of modulated light: three frequencies (80, 16
// and 120 MHz), each with three images shifted by 120 degrees, plus a tenth
// image that is not used. Every image is 512x424 with 11 bits per pixel.
//
// The steps follow libfreenect2, with two differences: a separable 3x3 mean
// takes the place of the bilateral filter, and pixels where the averaged
// vectors disagree (edges, saturated neighbours) are discarded.
class DepthNeon {
public:
    static constexpr std::size_t kWidth = 512;
    static constexpr std::size_t kHeight = 424;
    static constexpr std::size_t kPixels = kWidth * kHeight;
    static constexpr std::size_t kPacketSize = kWidth * kHeight * 11 / 8 * 10;

    // Total CPU time per step, summed over the threads. Milliseconds.
    struct Times {
        double demodulate = 0;
        double smooth = 0;
        double unwrap = 0;
        double edges = 0;
    };

    // p0: three tables of kPixels phase offsets, one per frequency.
    // x, z: tables of kPixels values, as given by libfreenect2.
    DepthNeon(const std::uint16_t* p0, const float* x, const float* z, unsigned threads);
    ~DepthNeon();
    DepthNeon(const DepthNeon&) = delete;
    DepthNeon& operator=(const DepthNeon&) = delete;

    // `packet` holds kPacketSize bytes. Depth in millimetres, 0 when invalid or
    // outside [min, max]. `infrared` may be null.
    void computeDepth(const std::uint8_t* packet, float min, float max, float* depth,
                      float* infrared);
    void computeInfrared(const std::uint8_t* packet, float* infrared);

    unsigned threads() const { return count_; }
    Times takeTimes();

private:
    struct Worker;
    enum class Pass { Depth, Edges, Infrared };

    void run(Pass pass);
    void loop(unsigned index);
    void work(unsigned index);
    void depthRows(Worker& worker, std::size_t first, std::size_t last);
    void edgeRows(Worker& worker, std::size_t first, std::size_t last);
    void infraredRows(Worker& worker, std::size_t first, std::size_t last);

    unsigned count_;
    // Four values per pixel and frequency, in the order used by the sensor.
    std::vector<std::int16_t> rotation_;
    std::vector<float> scale_;   // turns to millimetres
    std::vector<float> offset_;  // correction for the distance from the emitter
    std::vector<float> rawDepth_;
    std::vector<float> amplitude_;
    std::vector<Worker> workers_;

    const std::uint8_t* packet_ = nullptr;
    float min_ = 0;
    float max_ = 0;
    float* depth_ = nullptr;
    float* infrared_ = nullptr;

    std::mutex mutex_;
    std::condition_variable start_;
    std::condition_variable done_;
    Pass pass_ = Pass::Depth;
    std::uint64_t round_ = 0;
    unsigned running_ = 0;
    bool stop_ = false;
    std::vector<std::thread> pool_;
};

}  // namespace kinect
