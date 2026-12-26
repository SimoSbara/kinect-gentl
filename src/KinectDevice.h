// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <libfreenect2/libfreenect2.hpp>

#include "FrameClock.h"
#include "backend/IDeviceBackend.h"

namespace kinect {

struct Settings {
    std::uint32_t component = 0;
    std::uint32_t pixelFormat = 0;
    std::uint32_t width = 0;
    std::uint32_t height = 0;
    std::size_t payloadSize = 0;
    std::uint32_t depthMin = 0;
    std::uint32_t depthMax = 0;
    std::uint32_t frameRateMilliHz = 0;
};

// The first Kinect found, kept open and reopened after a disconnection.
//
// libfreenect2 can take seconds to open, start and stop the sensor, longer than
// the clients wait for a reply: its calls are all made by a thread of this
// class, and the functions below never wait for them.
class KinectDevice : private libfreenect2::FrameListener {
public:
    explicit KinectDevice(bool useCpu);  // for the depth, instead of OpenCL
    ~KinectDevice() override;

    // Empty if no Kinect was opened in time. The serial number never changes
    // afterwards: another Kinect connected later is ignored.
    std::string waitSerial(std::chrono::milliseconds timeout);
    std::string firmware();
    bool isConnected();

    void start(const Settings& settings);  // throws if the Kinect is missing
    void stop();
    bool isAcquiring();
    void update(const Settings& settings);  // depth range and frame rate

    // Returns false on timeout; throws Io once the Kinect is lost. Only the
    // most recent frame is kept.
    bool waitFrame(rgbd::FrameInfo& info, std::vector<std::uint8_t>& pixels,
                   std::chrono::milliseconds timeout);

private:
    using Clock = std::chrono::steady_clock;
    enum class Stream { None, Color, Depth };

    bool onNewFrame(libfreenect2::Frame::Type type, libfreenect2::Frame* frame) override;
    void handleFrame(libfreenect2::Frame::Type type, const libfreenect2::Frame& frame);

    void run() noexcept;
    bool connect();
    bool switchStream(Stream from, Stream to);
    void disconnect();
    void fail(const std::string& reason);  // requires mutex_

    const bool useCpu_;
    std::mutex mutex_;  // protects the fields below
    std::condition_variable workChanged_;
    std::condition_variable frameReady_;
    std::condition_variable connectedChanged_;
    bool quit_ = false;
    bool connected_ = false;
    std::string serial_;
    std::string firmware_ = "unknown";
    bool acquiring_ = false;
    std::uint64_t acquisition_ = 0;  // incremented by every start
    Settings settings_;
    std::string failure_;  // why the last acquisition ended by itself
    Clock::time_point lastFrame_{};  // or the start of the stream
    bool receiving_ = false;         // a frame arrived since then
    TimestampExtender timestamps_;
    FrameSelector selector_;
    bool hasFrame_ = false;
    rgbd::FrameInfo info_;
    std::vector<std::uint8_t> pixels_;
    std::vector<std::uint8_t> spare_;

    // Used only by the thread.
    std::unique_ptr<libfreenect2::Freenect2> context_;
    std::unique_ptr<libfreenect2::Freenect2Device> device_;
    std::thread thread_;  // last: it uses all the others
};

}  // namespace kinect
