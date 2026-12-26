// SPDX-License-Identifier: Apache-2.0
#include "KinectDevice.h"

#include <cstdio>
#include <exception>
#include <utility>

#include "Conversion.h"
#include "backend/DeviceRegisters.h"
#include "common/Error.h"

namespace kinect {
namespace {

using libfreenect2::Frame;
using rgbd::Error;
using rgbd::ErrorCode;
using std::chrono::milliseconds;
namespace reg = rgbd::reg;

constexpr milliseconds kRetryTime{2000};
constexpr milliseconds kFirstFrameTimeout{6000};
constexpr milliseconds kFrameTimeout{2000};

void log(const std::string& text) { std::fprintf(stderr, "%s\n", text.c_str()); }

}  // namespace

KinectDevice::KinectDevice(bool useCpu) : useCpu_(useCpu) {
    thread_ = std::thread(&KinectDevice::run, this);
}

KinectDevice::~KinectDevice() {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        quit_ = true;
        acquiring_ = false;
    }
    workChanged_.notify_all();
    thread_.join();
}

std::string KinectDevice::waitSerial(milliseconds timeout) {
    std::unique_lock<std::mutex> lock(mutex_);
    connectedChanged_.wait_for(lock, timeout, [this] { return connected_; });
    return connected_ ? serial_ : std::string();
}

std::string KinectDevice::firmware() {
    std::lock_guard<std::mutex> lock(mutex_);
    return firmware_;
}

bool KinectDevice::isConnected() {
    std::lock_guard<std::mutex> lock(mutex_);
    return connected_;
}

void KinectDevice::start(const Settings& settings) {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!connected_) throw Error(ErrorCode::Io, "the Kinect is not connected");
        settings_ = settings;
        acquiring_ = true;
        ++acquisition_;
        failure_.clear();
        hasFrame_ = false;
        selector_.restart();
        selector_.setRate(settings.frameRateMilliHz,
                          settings.frameRateMilliHz == reg::kMaxFrameRateMilliHz);
    }
    workChanged_.notify_all();
}

void KinectDevice::stop() {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        acquiring_ = false;
        hasFrame_ = false;
    }
    workChanged_.notify_all();
}

bool KinectDevice::isAcquiring() {
    std::lock_guard<std::mutex> lock(mutex_);
    return acquiring_;
}

void KinectDevice::update(const Settings& settings) {
    std::lock_guard<std::mutex> lock(mutex_);
    settings_.depthMin = settings.depthMin;
    settings_.depthMax = settings.depthMax;
    if (settings_.frameRateMilliHz == settings.frameRateMilliHz) return;
    settings_.frameRateMilliHz = settings.frameRateMilliHz;
    selector_.setRate(settings.frameRateMilliHz,
                      settings.frameRateMilliHz == reg::kMaxFrameRateMilliHz);
}

bool KinectDevice::waitFrame(rgbd::FrameInfo& info, std::vector<std::uint8_t>& pixels,
                             milliseconds timeout) {
    std::unique_lock<std::mutex> lock(mutex_);
    frameReady_.wait_for(lock, timeout, [this] { return hasFrame_ || !failure_.empty(); });
    if (!failure_.empty()) throw Error(ErrorCode::Io, failure_);
    if (!hasFrame_) return false;
    info = info_;
    pixels.swap(pixels_);
    hasFrame_ = false;
    return true;
}

// Called by the threads of libfreenect2, which keeps the frame.
bool KinectDevice::onNewFrame(Frame::Type type, Frame* frame) {
    try {
        handleFrame(type, *frame);
    } catch (const std::exception& error) {
        log(std::string("frame dropped: ") + error.what());
    }
    return false;
}

void KinectDevice::handleFrame(Frame::Type type, const Frame& frame) {
    Settings settings;
    rgbd::FrameInfo info;
    std::uint64_t acquisition = 0;
    std::vector<std::uint8_t> pixels;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        const Frame::Type wanted = settings_.component == reg::kComponentRange      ? Frame::Depth
                                   : settings_.component == reg::kComponentInfrared ? Frame::Ir
                                                                                    : Frame::Color;
        if (type != wanted || frame.status != 0) return;
        lastFrame_ = Clock::now();
        receiving_ = true;
        if (!acquiring_) return;
        info.timestampNs = timestamps_.toNanoseconds(frame.timestamp);
        if (!selector_.select(frame.sequence, info.timestampNs, info.frameId)) return;
        settings = settings_;
        acquisition = acquisition_;
        pixels.swap(spare_);
    }

    const bool isColor = type == Frame::Color;
    const std::size_t scale = isColor ? 2 : 1;
    if (frame.width != scale * settings.width || frame.height != scale * settings.height ||
        frame.bytes_per_pixel != 4)
        throw Error(ErrorCode::Io, "unexpected frame format");
    pixels.resize(settings.payloadSize);
    const auto* values = reinterpret_cast<const float*>(frame.data);
    if (isColor)
        convertColor(frame.data, frame.format == Frame::RGBX, pixels.data());
    else if (type == Frame::Depth)
        convertDepth(values, settings.depthMin, settings.depthMax, pixels.data());
    else
        convertInfrared(values, pixels.data());

    info.pixelFormat = settings.pixelFormat;
    info.width = settings.width;
    info.height = settings.height;
    info.payloadSize = pixels.size();
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (acquiring_ && acquisition == acquisition_) {
            info_ = info;
            pixels_.swap(pixels);
            hasFrame_ = true;
        }
        spare_.swap(pixels);
    }
    frameReady_.notify_all();
}

void KinectDevice::fail(const std::string& reason) {
    log(reason);
    connected_ = false;
    if (acquiring_) failure_ = reason;
    acquiring_ = false;
    hasFrame_ = false;
    frameReady_.notify_all();
}

void KinectDevice::run() noexcept {
    Stream current = Stream::None;
    std::unique_lock<std::mutex> lock(mutex_);
    while (!quit_) {
        std::string error;
        try {
            if (!connected_) {
                lock.unlock();
                disconnect();
                current = Stream::None;
                const bool found = connect();
                lock.lock();
                if (!found) workChanged_.wait_for(lock, kRetryTime, [this] { return quit_; });
                continue;
            }

            const Stream wanted = !acquiring_ ? Stream::None
                                  : settings_.component == reg::kComponentIntensity ? Stream::Color
                                                                                    : Stream::Depth;
            if (wanted != current) {
                lock.unlock();
                const bool switched = switchStream(current, wanted);
                lock.lock();
                current = wanted;
                lastFrame_ = Clock::now();
                receiving_ = false;
                if (!switched) error = "the Kinect does not answer";
            } else if (current == Stream::None) {
                workChanged_.wait(lock);
            } else {
                const auto timeout = receiving_ ? kFrameTimeout : kFirstFrameTimeout;
                if (Clock::now() - lastFrame_ > timeout)
                    error = "the Kinect sends no more frames";
                else
                    workChanged_.wait_for(lock, milliseconds(200));
            }
        } catch (const std::exception& exception) {
            if (!lock.owns_lock()) lock.lock();
            error = exception.what();
        }
        if (!error.empty()) fail(error);
    }
    connected_ = false;
    lock.unlock();
    disconnect();
}

bool KinectDevice::connect() {
    context_ = std::make_unique<libfreenect2::Freenect2>();
    std::string serial;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        serial = serial_;
    }
    const int count = context_->enumerateDevices();
    int index = 0;
    while (index < count && !serial.empty() && context_->getDeviceSerialNumber(index) != serial)
        ++index;
    if (index >= count) return false;
    serial = context_->getDeviceSerialNumber(index);

    // libfreenect2 deletes the pipeline, even when it fails.
    device_.reset(useCpu_ ? context_->openDevice(index, new libfreenect2::CpuPacketPipeline())
                          : context_->openDevice(index));
    if (!device_) return false;
    // The whole range: the one chosen by the client is applied to the frames.
    libfreenect2::Freenect2Device::Config config;
    config.MinDepth = 0.0f;
    config.MaxDepth = static_cast<float>(reg::kDepthLimit) / 1000.0f + 0.01f;
    device_->setConfiguration(config);
    device_->setColorFrameListener(this);
    device_->setIrAndDepthFrameListener(this);

    log("Kinect " + serial + " connected");
    {
        std::lock_guard<std::mutex> lock(mutex_);
        serial_ = serial;
        connected_ = true;
    }
    connectedChanged_.notify_all();
    return true;
}

bool KinectDevice::switchStream(Stream from, Stream to) {
    if (from != Stream::None && !device_->stop()) return false;
    if (to == Stream::None) return true;
    // One stream at a time: decoding both would only waste processor time.
    if (!device_->startStreams(to == Stream::Color, to == Stream::Depth)) return false;
    const std::string firmware = device_->getFirmwareVersion();
    std::lock_guard<std::mutex> lock(mutex_);
    firmware_ = firmware;
    return true;
}

void KinectDevice::disconnect() {
    device_.reset();  // stops and closes it
    context_.reset();
}

}  // namespace kinect
