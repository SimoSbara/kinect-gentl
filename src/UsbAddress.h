// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <string>

namespace kinect {

#ifndef KINECT_USB_DEVICES
#define KINECT_USB_DEVICES "/sys/bus/usb/devices"
#endif

// Where Linux sees the Kinect with that serial number, as "bus-device". It changes
// every time the Kinect is plugged in. Empty if it is missing, or on other systems.
std::string findUsbAddress(const std::string& serial, const char* devices = KINECT_USB_DEVICES);

}  // namespace kinect
