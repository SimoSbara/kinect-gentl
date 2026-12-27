// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <memory>

#include "backend/IDeviceBackend.h"

namespace kinect {

class KinectDevice;
struct Processing;
struct Settings;

// Publishes one Kinect v2 with the registers of KinectRegisters.h. Like a
// real camera, it keeps its settings from one session to the next, until the
// server ends. DeviceServer never opens two sessions at the same time.
class KinectBackend : public rgbd::IDeviceBackend {
public:
    explicit KinectBackend(const Processing& processing);
    ~KinectBackend() override;

    std::vector<rgbd::DeviceDescriptor> discover(std::chrono::milliseconds timeout) override;
    std::unique_ptr<rgbd::IDeviceSession> open(const std::string& deviceId) override;
    bool isConnected() const;

private:
    std::shared_ptr<KinectDevice> device_;
    rgbd::DeviceDescriptor descriptor_;
    std::shared_ptr<Settings> settings_;
};

}  // namespace kinect
