// SPDX-License-Identifier: Apache-2.0
//
// Counts the depth frames that a Kinect v2 loses on the USB, without server,
// network and colour:
//     usb_check [seconds] [threads]
// With `threads`, every frame is also processed by DepthNeon.
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <thread>
#include <vector>

#include <libfreenect2/libfreenect2.hpp>
#include <libfreenect2/logger.h>
#include <libfreenect2/packet_pipeline.h>

#include "../src/Conversion.h"
#include "../src/DepthNeon.h"
#include "../src/UsbTransfers.h"

namespace {

using kinect::DepthNeon;
using libfreenect2::Frame;

class Counter : public libfreenect2::FrameListener {
public:
    bool onNewFrame(Frame::Type type, Frame* frame) override {
        if (type != Frame::Depth || !counting) return false;
        if (received == 0) first = frame->sequence;
        last = frame->sequence;
        ++received;
        if (engine && frame->bytes_per_pixel >= DepthNeon::kPacketSize)
            engine->computeDepth(frame->data, 0.0f, 65535.0f, depth.data(), nullptr);
        return false;
    }

    std::atomic<bool> counting{false};
    std::uint32_t received = 0;
    std::uint32_t first = 0;
    std::uint32_t last = 0;
    std::unique_ptr<DepthNeon> engine;
    std::vector<float> depth = std::vector<float>(DepthNeon::kPixels);
};

}  // namespace

int main(int argc, char** argv) {
    const int seconds = argc > 1 ? std::atoi(argv[1]) : 15;
    const int threads = argc > 2 ? std::atoi(argv[2]) : 0;
    if (argc > 3 || seconds < 1 || threads < 0 || threads > 16) {
        std::fprintf(stderr, "usage: %s [seconds] [threads, 0 to 16]\n", argv[0]);
        return 2;
    }
    kinect::useLargeUsbTransfers();  // as the server
    libfreenect2::setGlobalLogger(libfreenect2::createConsoleLogger(libfreenect2::Logger::Warning));
    Counter counter;  // outlives the device
    libfreenect2::Freenect2 context;
    if (context.enumerateDevices() == 0) {
        std::fprintf(stderr, "no Kinect found\n");
        return 1;
    }
    auto* pipeline = new libfreenect2::DumpPacketPipeline();  // deleted by the device
    const std::unique_ptr<libfreenect2::Freenect2Device> device(context.openDefaultDevice(pipeline));
    if (!device) {
        std::fprintf(stderr, "cannot open the Kinect\n");
        return 1;
    }
    device->setIrAndDepthFrameListener(&counter);
    if (!device->startStreams(false, true)) {
        std::fprintf(stderr, "the Kinect does not start\n");
        return 1;
    }
    if (threads > 0) {
        std::size_t p0Size = 0, xSize = 0, zSize = 0;
        const unsigned char* response = pipeline->getDepthP0Tables(&p0Size);
        const float* x = pipeline->getDepthXTable(&xSize);
        const float* z = pipeline->getDepthZTable(&zSize);
        const std::vector<std::uint16_t> p0 = kinect::readP0Tables(response, p0Size);
        if (p0.empty() || !x || !z) {
            std::fprintf(stderr, "the calibration is missing\n");
            return 1;
        }
        counter.engine = std::make_unique<DepthNeon>(p0.data(), x, z, static_cast<unsigned>(threads));
    }
    std::this_thread::sleep_for(std::chrono::seconds(3));  // the start is irregular
    counter.counting = true;
    std::this_thread::sleep_for(std::chrono::seconds(seconds));
    counter.counting = false;
    device->stop();
    device->close();
    if (counter.received < 2) {
        std::fprintf(stderr, "no frames\n");
        return 1;
    }
    const std::uint32_t sent = counter.last - counter.first + 1;
    std::printf("%u frames of %u, %.1f%% lost\n", static_cast<unsigned>(counter.received),
                static_cast<unsigned>(sent), 100.0 * (sent - counter.received) / sent);
    return 0;
}
