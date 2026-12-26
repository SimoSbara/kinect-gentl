// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <memory>

#include "backend/IDeviceBackend.h"

namespace kinect {

class KinectDevice;

// Publishes one Kinect v2 with the registers of rgbd::SimulatedBackend.
class KinectBackend : public rgbd::IDeviceBackend {
public:
    explicit KinectBackend(bool useCpu);
    ~KinectBackend() override;

    std::vector<rgbd::DeviceDescriptor> discover(std::chrono::milliseconds timeout) override;
    std::unique_ptr<rgbd::IDeviceSession> open(const std::string& deviceId) override;

private:
    std::shared_ptr<KinectDevice> device_;
    rgbd::DeviceDescriptor descriptor_;
};

}  // namespace kinect
