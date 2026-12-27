// SPDX-License-Identifier: Apache-2.0
#include "UsbAddress.h"

#include <filesystem>
#include <fstream>
#include <system_error>

namespace kinect {
namespace {

std::string readWord(const std::filesystem::path& path) {
    std::ifstream file(path);
    std::string word;
    file >> word;
    return word;
}

}  // namespace

std::string findUsbAddress(const std::string& serial, const char* devices) {
    std::error_code error;
    std::filesystem::directory_iterator it(devices, error);
    for (const std::filesystem::directory_iterator end; !error && it != end; it.increment(error)) {
        const std::filesystem::path& device = it->path();
        if (readWord(device / "idVendor") != "045e" || readWord(device / "serial") != serial) continue;
        const std::string bus = readWord(device / "busnum");
        const std::string number = readWord(device / "devnum");
        if (!bus.empty() && !number.empty()) return bus + "-" + number;
    }
    return {};
}

}  // namespace kinect
