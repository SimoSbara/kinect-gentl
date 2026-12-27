// SPDX-License-Identifier: Apache-2.0
#include "KinectDevice.h"

#include <cstdio>
#include <exception>
#include <utility>

#include <libfreenect2/logger.h>
#include <libfreenect2/packet_pipeline.h>

#ifdef KINECT_NEON
#include "DepthNeon.h"
#endif
#include "Conversion.h"
#include "KinectRegisters.h"
#include "UsbAddress.h"
#include "common/Error.h"

namespace kinect {
namespace {

using libfreenect2::Frame;
using rgbd::Error;
using rgbd::ErrorCode;
using std::chrono::milliseconds;

constexpr milliseconds kRetryTime{2000};
constexpr milliseconds kFirstFrameTimeout{6000};
constexpr milliseconds kFrameTimeout{2000};
constexpr milliseconds kUsbCheckTime{1000};
constexpr std::uint32_t kSpeedFrames = 150;  // between two messages

void log(const std::string& text) { std::fprintf(stderr, "%s\n", text.c_str()); }

// Which frames of libfreenect2 hold the component.
Frame::Type frameType(std::uint32_t component) {
    if (component == reg::kComponentIntensity) return Frame::Color;
#ifdef KINECT_NEON
    return Frame::Depth;  // the raw data; as Ir they come too, but in a buffer of the library
#else
    return component == reg::kComponentInfrared ? Frame::Ir : Frame::Depth;
#endif
}

}  // namespace

KinectDevice::KinectDevice(const Processing& processing) : processing_(processing) {
#ifdef KINECT_NEON
    converter_ = std::thread(&KinectDevice::runConverter, this);
#endif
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
#ifdef KINECT_NEON
    jobReady_.notify_all();
    converter_.join();
#endif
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
        speedFrames_ = 0;
        speedTime_ = {};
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
        failure_.clear();  // the clients open the next stream before they start it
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

// Called by the threads of libfreenect2. Returns true to keep the frame.
bool KinectDevice::onNewFrame(Frame::Type type, Frame* frame) {
    try {
        Job job;
        if (!accept(type, *frame, job)) return false;
#ifdef KINECT_NEON
        job.frame.reset(frame);
        {
            std::lock_guard<std::mutex> lock(mutex_);
            std::swap(nextJob_, job);  // the one that was waiting is lost
        }
        jobReady_.notify_all();
        return true;
#else
        job.frame.reset(frame, [](const Frame*) {});  // it stays of libfreenect2
        process(job);
#endif
    } catch (const std::exception& error) {
        log(std::string("frame dropped: ") + error.what());
    }
    return false;
}

bool KinectDevice::accept(Frame::Type type, const Frame& frame, Job& job) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (type != frameType(settings_.component) || frame.status != 0) return false;
#ifdef KINECT_NEON
    if (type == Frame::Depth && !depthNeon_) return false;  // no calibration yet
#endif
    lastFrame_ = Clock::now();
    if (!receiving_) {
        // libfreenect2 starts a stream with the last frame of the previous one.
        receiving_ = true;
        return false;
    }
    if (!acquiring_) return false;
    job.info.timestampNs = timestamps_.toNanoseconds(frame.timestamp);
    if (!selector_.select(frame.sequence, job.info.timestampNs, job.info.frameId)) return false;
    job.settings = settings_;
    job.acquisition = acquisition_;
    return true;
}

void KinectDevice::process(const Job& job) {
    const Settings& settings = job.settings;
    std::vector<std::uint8_t> pixels;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        pixels.swap(spare_);
    }
    const Clock::time_point begin = Clock::now();
    rgbd::FrameInfo info = job.info;
    info.pixelFormat = settings.pixelFormat;
    info.width = settings.width;
    info.height = settings.height;
    info.payloadSize = settings.payloadSize;
    convert(*job.frame, settings, info, pixels);
    const Clock::duration time = Clock::now() - begin;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (acquiring_ && job.acquisition == acquisition_) {
            info_ = info;
            pixels_.swap(pixels);
            hasFrame_ = true;
            logSpeed(job.frame->sequence, time);
        }
        spare_.swap(pixels);
    }
    frameReady_.notify_all();
}

#ifdef KINECT_NEON

void KinectDevice::runConverter() noexcept {
    std::unique_lock<std::mutex> lock(mutex_);
    while (true) {
        jobReady_.wait(lock, [this] { return quit_ || nextJob_.frame; });
        if (quit_) return;
        Job job;
        std::swap(job, nextJob_);
        lock.unlock();
        try {
            process(job);
        } catch (const std::exception& error) {
            log(std::string("frame dropped: ") + error.what());
        }
        job.frame.reset();  // frees the memory without holding the mutex
        lock.lock();
    }
}

// The frames are raw: their size is in bytes_per_pixel.
void KinectDevice::convert(const Frame& frame, const Settings& settings,
                           rgbd::FrameInfo& info, std::vector<std::uint8_t>& pixels) {
    if (frame.format != Frame::Raw) throw Error(ErrorCode::Io, "unexpected frame format");
    if (settings.component == reg::kComponentIntensity) {
        // The client decodes it: it is faster, and the network carries less.
        pixels.assign(frame.data, frame.data + frame.bytes_per_pixel);
        info.encoding = rgbd::Encoding::JpegMirrored;
        info.encodedSize = pixels.size();
        return;
    }
    if (frame.bytes_per_pixel < DepthNeon::kPacketSize)
        throw Error(ErrorCode::Io, "incomplete depth packet");
    pixels.resize(info.payloadSize);
    values_.resize(DepthNeon::kPixels);
    if (settings.component == reg::kComponentRange) {
        depthNeon_->computeDepth(frame.data, 0.0f, 65535.0f, values_.data(), nullptr);
        convertDepth(values_.data(), settings.depthMin, settings.depthMax, pixels.data());
    } else {
        depthNeon_->computeInfrared(frame.data, values_.data());
        convertInfrared(values_.data(), pixels.data());
    }
}

#else

void KinectDevice::convert(const Frame& frame, const Settings& settings,
                           rgbd::FrameInfo& info, std::vector<std::uint8_t>& pixels) {
    const bool isColor = settings.component == reg::kComponentIntensity;
    const std::size_t scale = isColor ? 2 : 1;
    if (frame.width != scale * settings.width || frame.height != scale * settings.height ||
        frame.bytes_per_pixel != 4)
        throw Error(ErrorCode::Io, "unexpected frame format");
    pixels.resize(info.payloadSize);
    const auto* values = reinterpret_cast<const float*>(frame.data);
    if (isColor)
        convertColor(frame.data, frame.format == Frame::RGBX, pixels.data());
    else if (settings.component == reg::kComponentRange)
        convertDepth(values, settings.depthMin, settings.depthMax, pixels.data());
    else
        convertInfrared(values, pixels.data());
}

#endif

// With LIBFREENECT2_LOGGER_LEVEL=debug. Requires mutex_. A frame can be missing
// because it was damaged, skipped, or not wanted at the chosen frame rate.
void KinectDevice::logSpeed(std::uint32_t sequence, Clock::duration time) {
    const libfreenect2::Logger* logger = libfreenect2::getGlobalLogger();
    if (!logger || logger->level() < libfreenect2::Logger::Debug) return;
    const Clock::time_point now = Clock::now();
    if (speedFrames_ > 0) speedTime_ += time;
    if (speedFrames_++ == 0) {
        speedStart_ = now;
        speedSequence_ = sequence;
        return;
    }
    if (speedFrames_ <= kSpeedFrames) return;
    using Seconds = std::chrono::duration<double>;
    char text[120];
    std::snprintf(text, sizeof(text), "%.1f frames/s, %.1f ms to convert each, %d missing of %u",
                  kSpeedFrames / Seconds(now - speedStart_).count(),
                  1000 * Seconds(speedTime_).count() / kSpeedFrames,
                  static_cast<int>(sequence - speedSequence_ - kSpeedFrames),
                  static_cast<unsigned>(sequence - speedSequence_));
    log(text);
    speedFrames_ = 1;  // this frame is the start of the next group
    speedStart_ = now;
    speedSequence_ = sequence;
    speedTime_ = {};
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

            // Without a stream nothing else tells that the Kinect was unplugged.
            if (!usbAddress_.empty() && Clock::now() - lastUsbCheck_ >= kUsbCheckTime) {
                lock.unlock();
                const bool present = findUsbAddress(serial_) == usbAddress_;
                lock.lock();
                lastUsbCheck_ = Clock::now();
                if (!present) {
                    fail("the Kinect was unplugged");
                    continue;
                }
            }

            const Stream wanted = !acquiring_ ? Stream::None
                                  : settings_.component == reg::kComponentIntensity ? Stream::Color
                                                                                    : Stream::Depth;
            if (wanted != current) {
                receiving_ = false;
                lock.unlock();
                const bool switched = switchStream(current, wanted);
                lock.lock();
                current = wanted;
                lastFrame_ = Clock::now();
                if (!switched) error = "the Kinect does not answer";
            } else if (current == Stream::None) {
                workChanged_.wait_for(lock, kUsbCheckTime);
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
#ifdef KINECT_NEON
    pipeline_ = new libfreenect2::DumpPacketPipeline();
    device_.reset(context_->openDevice(index, pipeline_));
#else
    device_.reset(processing_.useCpu
                      ? context_->openDevice(index, new libfreenect2::CpuPacketPipeline())
                      : context_->openDevice(index));
#endif
    if (!device_) return false;
    // The whole range: the one chosen by the client is applied to the frames.
    libfreenect2::Freenect2Device::Config config;
    config.MinDepth = 0.0f;
    config.MaxDepth = static_cast<float>(reg::kDepthLimit) / 1000.0f + 0.01f;
    device_->setConfiguration(config);
    device_->setColorFrameListener(this);
    device_->setIrAndDepthFrameListener(this);

    usbAddress_ = findUsbAddress(serial);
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
    if (!prepareProcessing()) return false;
    const std::string firmware = device_->getFirmwareVersion();
    std::lock_guard<std::mutex> lock(mutex_);
    firmware_ = firmware;
    return true;
}

// The sensor sends its calibration when a stream starts.
bool KinectDevice::prepareProcessing() {
#ifdef KINECT_NEON
    if (depthNeon_) return true;
    std::size_t p0Size = 0, xSize = 0, zSize = 0;
    const unsigned char* response = pipeline_->getDepthP0Tables(&p0Size);
    const float* x = pipeline_->getDepthXTable(&xSize);
    const float* z = pipeline_->getDepthZTable(&zSize);
    const std::vector<std::uint16_t> p0 = readP0Tables(response, p0Size);
    if (p0.empty() || !x || !z || xSize < DepthNeon::kPixels || zSize < DepthNeon::kPixels) {
        log("the calibration of the depth is missing");
        return false;
    }
    auto depthNeon = std::make_unique<DepthNeon>(p0.data(), x, z, processing_.threads);
    std::lock_guard<std::mutex> lock(mutex_);
    depthNeon_ = std::move(depthNeon);
#endif
    return true;
}

void KinectDevice::disconnect() {
    device_.reset();  // stops and closes it
    context_.reset();
}

}  // namespace kinect
