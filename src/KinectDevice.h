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

namespace libfreenect2 {
class DumpPacketPipeline;
}

namespace kinect {

class DepthNeon;

// How the frames are computed. With KINECT_NEON the raw data of the sensor are
// processed here, on `threads` threads; otherwise by libfreenect2.
struct Processing {
    bool useCpu = false;  // libfreenect2 only: instead of OpenCL, for the depth
    unsigned threads = 2;
};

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
    explicit KinectDevice(const Processing& processing);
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
    // A frame of the current acquisition, waiting to be converted.
    struct Job {
        std::shared_ptr<const libfreenect2::Frame> frame;
        Settings settings;
        rgbd::FrameInfo info;
        std::uint64_t acquisition = 0;
    };

    bool accept(libfreenect2::Frame::Type type, const libfreenect2::Frame& frame, Job& job);
    void process(const Job& job);
    void runConverter() noexcept;
    void convert(const libfreenect2::Frame& frame, const Settings& settings, rgbd::FrameInfo& info,
                 std::vector<std::uint8_t>& pixels);
    void logSpeed(std::uint32_t sequence, Clock::duration time);

    void run() noexcept;
    bool connect();
    bool switchStream(Stream from, Stream to);
    bool prepareProcessing();
    void disconnect();
    void fail(const std::string& reason);  // requires mutex_

    const Processing processing_;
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
    std::uint64_t lastFrameId_ = 0;  // given to the client, if hasLastFrame_
    bool hasLastFrame_ = false;
    rgbd::FrameInfo info_;
    std::vector<std::uint8_t> pixels_;
    std::vector<std::uint8_t> spare_;
#ifdef KINECT_NEON
    // Made once, when the first stream gives the calibration, and never changed.
    std::unique_ptr<DepthNeon> depthNeon_;
    std::vector<float> values_;  // used by the converter of the depth

    // libfreenect2 drops the next frame if its thread is busy: these threads
    // convert the frames instead. There are two because a colour frame can take
    // longer than the time between two frames; the depth is converted by one at
    // a time, with the threads of DepthNeon.
    std::condition_variable jobReady_;
    Job nextJob_;  // only the most recent
    bool depthBusy_ = false;
    std::vector<std::thread> converters_;
    libfreenect2::DumpPacketPipeline* pipeline_ = nullptr;  // belongs to device_
#endif

    // For the messages about the speed, protected by mutex_.
    std::uint32_t speedFrames_ = 0;
    std::uint32_t speedSequence_ = 0;
    Clock::time_point speedStart_{};
    Clock::duration speedTime_{};

    // Used only by the thread.
    std::unique_ptr<libfreenect2::Freenect2> context_;
    std::unique_ptr<libfreenect2::Freenect2Device> device_;
    std::thread thread_;  // last: it uses all the others
};

}  // namespace kinect
