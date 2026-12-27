// SPDX-License-Identifier: Apache-2.0
#include "KinectBackend.h"

#include <algorithm>
#include <cstring>
#include <mutex>
#include <utility>

#include "Conversion.h"
#include "KinectDevice.h"
#include "KinectRegisters.h"
#include "KinectXml.h"
#include "common/Error.h"
#include "common/RegisterMap.h"

namespace kinect {
namespace {

using rgbd::Error;
using rgbd::ErrorCode;

void selectComponent(Settings& settings, std::uint32_t component) {
    std::size_t width = kDepthWidth;
    std::size_t height = kDepthHeight;
    std::size_t bytesPerPixel = 2;
    std::uint32_t pixelFormat = 0;
    switch (component) {
        case reg::kComponentRange: pixelFormat = reg::kPfncCoord3D_C16; break;
        case reg::kComponentInfrared: pixelFormat = reg::kPfncMono16; break;
        case reg::kComponentIntensity:
            pixelFormat = reg::kPfncRGB8;
#ifdef KINECT_NEON
            width = kSensorColorWidth;  // the JPEG of the sensor is sent as it is
            height = kSensorColorHeight;
#else
            width = kColorWidth;
            height = kColorHeight;
#endif
            bytesPerPixel = 3;
            break;
        default: throw Error(ErrorCode::InvalidValue, "unsupported component");
    }
    settings.component = component;
    settings.pixelFormat = pixelFormat;
    settings.width = static_cast<std::uint32_t>(width);
    settings.height = static_cast<std::uint32_t>(height);
    settings.payloadSize = width * height * bytesPerPixel;
}

Settings defaultSettings() {
    Settings settings;
    selectComponent(settings, reg::kComponentRange);
    settings.depthMin = 500;
    settings.depthMax = reg::kDepthLimit;
    settings.frameRateMilliHz = reg::kMaxFrameRateMilliHz;
    return settings;
}

class KinectSession : public rgbd::IDeviceSession {
public:
    KinectSession(std::shared_ptr<KinectDevice> device, const rgbd::DeviceDescriptor& descriptor,
                  std::shared_ptr<Settings> settings)
        : device_(std::move(device)),
          descriptor_(descriptor),
          sharedSettings_(std::move(settings)),
          settings_(*sharedSettings_) {
        registers_.addString(reg::kVendorName, [this] { return descriptor_.vendor; });
        registers_.addString(reg::kModelName, [this] { return descriptor_.model; });
        registers_.addString(reg::kDeviceVersion, [this] { return descriptor_.version; });
        registers_.addString(reg::kSerialNumber, [this] { return descriptor_.serial; });
        registers_.addString(reg::kFirmwareVersion, [this] { return device_->firmware(); });
        registers_.addU32(
            reg::kComponentSelector, [this] { return settings_.component; },
            [this](std::uint32_t value) {
                Settings changed = settings_;
                selectComponent(changed, value);
                if (value == settings_.component) return;
                if (device_->isAcquiring() || paramsLocked_ != 0)
                    throw Error(ErrorCode::AccessDenied, "the component is locked while acquiring");
                settings_ = changed;
            });
        registers_.addU32(reg::kPixelFormat, [this] { return settings_.pixelFormat; });
        registers_.addU32(reg::kWidth, [this] { return settings_.width; });
        registers_.addU32(reg::kHeight, [this] { return settings_.height; });
        registers_.addU32(reg::kPayloadSize, [this] {
            return static_cast<std::uint32_t>(settings_.payloadSize);
        });
        registers_.addU32(
            reg::kDepthRangeMin, [this] { return settings_.depthMin; },
            [this](std::uint32_t value) {
                if (value > settings_.depthMax)
                    throw Error(ErrorCode::InvalidValue, "DepthRangeMin is above DepthRangeMax");
                settings_.depthMin = value;
                device_->update(settings_);
            });
        registers_.addU32(
            reg::kDepthRangeMax, [this] { return settings_.depthMax; },
            [this](std::uint32_t value) {
                if (value < settings_.depthMin || value > reg::kDepthLimit)
                    throw Error(ErrorCode::InvalidValue, "DepthRangeMax out of range");
                settings_.depthMax = value;
                device_->update(settings_);
            });
        registers_.addU32(
            reg::kAcquisitionStart, [] { return 0u; },
            [this](std::uint32_t value) {
                if (value != 0 && !device_->isAcquiring()) device_->start(settings_);
            });
        registers_.addU32(
            reg::kAcquisitionStop, [] { return 0u; },
            [this](std::uint32_t value) {
                if (value != 0) device_->stop();
            });
        registers_.addU32(
            reg::kTLParamsLocked, [this] { return paramsLocked_; },
            [this](std::uint32_t value) {
                if (value > 1) throw Error(ErrorCode::InvalidValue, "TLParamsLocked is 0 or 1");
                paramsLocked_ = value;
            });
        registers_.addU32(
            reg::kFrameRateMilliHz, [this] { return settings_.frameRateMilliHz; },
            [this](std::uint32_t value) {
                if (value < reg::kMinFrameRateMilliHz || value > reg::kMaxFrameRateMilliHz)
                    throw Error(ErrorCode::InvalidValue, "frame rate out of range");
                settings_.frameRateMilliHz = value;
                device_->update(settings_);
            });
    }

    ~KinectSession() override { device_->stop(); }

    std::string xml() override { return kinectXml(); }

    void readRegisters(std::uint64_t address, void* dst, std::size_t size) override {
        std::lock_guard<std::mutex> lock(mutex_);
        registers_.read(address, dst, size);
    }

    void writeRegisters(std::uint64_t address, const void* src, std::size_t size) override {
        std::lock_guard<std::mutex> lock(mutex_);
        registers_.write(address, src, size);
    }

    void startStream() override {}
    void stopStream() override {}

    bool waitFrame(rgbd::FrameInfo& info, std::chrono::milliseconds timeout) override {
        return device_->waitFrame(info, pixels_, timeout);
    }

    std::size_t readPayload(std::uint8_t* dst, std::size_t capacity) override {
        const std::size_t count = std::min(capacity, pixels_.size());
        std::memcpy(dst, pixels_.data(), count);
        return count;
    }

    void skipPayload() override {}

private:
    const std::shared_ptr<KinectDevice> device_;
    const rgbd::DeviceDescriptor descriptor_;
    const std::shared_ptr<Settings> sharedSettings_;
    std::mutex mutex_;  // protects the fields below
    rgbd::RegisterMap registers_;
    Settings& settings_;  // kept by the backend for the next session
    std::uint32_t paramsLocked_ = 0;

    std::vector<std::uint8_t> pixels_;  // acquisition thread only
};

}  // namespace

KinectBackend::KinectBackend(const Processing& processing)
    : device_(std::make_shared<KinectDevice>(processing)),
      settings_(std::make_shared<Settings>(defaultSettings())) {}
KinectBackend::~KinectBackend() = default;

bool KinectBackend::isConnected() const { return device_->isConnected(); }

std::vector<rgbd::DeviceDescriptor> KinectBackend::discover(std::chrono::milliseconds timeout) {
    const std::string serial = device_->waitSerial(timeout);
    if (serial.empty()) return {};
    descriptor_ = {"KINECT-V2-" + serial, "Microsoft", "Kinect v2", serial, KINECT_SERVER_VERSION,
                   false};
    return {descriptor_};
}

std::unique_ptr<rgbd::IDeviceSession> KinectBackend::open(const std::string& deviceId) {
    if (descriptor_.id.empty() || deviceId != descriptor_.id)
        throw Error(ErrorCode::NotFound, "unknown device " + deviceId);
    if (!device_->isConnected()) throw Error(ErrorCode::Io, "the Kinect is not connected");
    return std::make_unique<KinectSession>(device_, descriptor_, settings_);
}

}  // namespace kinect
