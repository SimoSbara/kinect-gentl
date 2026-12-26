// SPDX-License-Identifier: Apache-2.0
//
// Saves raw frames and the calibration of a Kinect v2, to develop and compare
// the depth processing without the camera:
//     record_raw DIRECTORY [frames]
//
// DIRECTORY must exist. All the files are little endian:
//   depth_NN.raw  10 images of 512x424 pixels, 11 bits each, as sent by the sensor
//   color_NN.jpg
//   p0.raw        3 tables of 424x512 uint16, the phase offset of each pixel
//   x.raw, z.raw  424x512 float
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <mutex>
#include <string>
#include <vector>

#include <libfreenect2/libfreenect2.hpp>
#include <libfreenect2/logger.h>
#include <libfreenect2/packet_pipeline.h>

#include "../src/Conversion.h"
#include "../src/UsbTransfers.h"

namespace {

using libfreenect2::Frame;
using Bytes = std::vector<unsigned char>;

constexpr std::size_t kPixels = 512 * 424;
constexpr std::size_t kDepthSize = kPixels * 11 / 8 * 10;
constexpr std::size_t kColorFrames = 5;

class Recorder : public libfreenect2::FrameListener {
public:
    explicit Recorder(std::size_t count) : count_(count) {}

    bool onNewFrame(Frame::Type type, Frame* frame) override {
        std::lock_guard<std::mutex> lock(mutex_);
        const std::size_t size = frame->bytes_per_pixel;  // of the whole packet
        if (type == Frame::Depth && depth.size() < count_) {
            // The first frames of a stream may be incomplete or still adapting.
            if (++seen_ > 15 && size >= kDepthSize)
                depth.emplace_back(frame->data, frame->data + kDepthSize);
        } else if (type == Frame::Color && color.size() < kColorFrames && seen_ > 15) {
            color.emplace_back(frame->data, frame->data + size);
        }
        if (isComplete()) complete_.notify_all();
        return false;  // the frame stays of libfreenect2
    }

    bool wait(std::chrono::seconds timeout) {
        std::unique_lock<std::mutex> lock(mutex_);
        return complete_.wait_for(lock, timeout, [this] { return isComplete(); });
    }

    std::vector<Bytes> depth;
    std::vector<Bytes> color;

private:
    bool isComplete() const { return depth.size() >= count_ && color.size() >= kColorFrames; }

    const std::size_t count_;
    std::size_t seen_ = 0;
    std::mutex mutex_;
    std::condition_variable complete_;
};

bool save(const std::string& path, const void* data, std::size_t size) {
    std::ofstream file(path, std::ios::binary);
    file.write(static_cast<const char*>(data), static_cast<std::streamsize>(size));
    file.close();
    const bool ok = file.good();
    if (!ok) std::fprintf(stderr, "cannot write %s\n", path.c_str());
    return ok;
}

std::string numbered(const char* name, std::size_t i, const char* extension) {
    char text[64];
    std::snprintf(text, sizeof(text), "/%s_%02u.%s", name, static_cast<unsigned>(i), extension);
    return text;
}

// How much the offset changes from a pixel to the next one on its right.
void describe(const std::vector<std::uint16_t>& tables) {
    for (std::size_t t = 0; t < 3; ++t) {
        std::vector<std::size_t> histogram(65536);
        const std::uint16_t* p = &tables[t * kPixels];
        std::uint16_t low = 65535, high = 0;
        std::size_t total = 0;
        for (std::size_t y = 0; y < 424; ++y)
            for (std::size_t x = 0; x < 512; ++x) {
                const std::uint16_t value = p[y * 512 + x];
                if (value < low) low = value;
                if (value > high) high = value;
                if (x == 511) continue;
                ++histogram[std::abs(value - p[y * 512 + x + 1])];
                ++total;
            }
        const auto degrees = [](std::size_t value) { return static_cast<double>(value) * 0.000031 * 180; };
        const auto percentile = [&](double part) {
            std::size_t sum = 0, i = 0;
            while (i < 65535 && (sum += histogram[i]) < part * static_cast<double>(total)) ++i;
            return degrees(i);
        };
        std::printf("p0 table %u: %.1f..%.1f degrees, step between neighbours: median %.3f, 99%% %.3f, "
                    "99.9%% %.3f\n", static_cast<unsigned>(t), degrees(low), degrees(high),
                    percentile(0.5), percentile(0.99), percentile(0.999));
    }
}

}  // namespace

int main(int argc, char** argv) {
    const long count = argc > 2 ? std::strtol(argv[2], nullptr, 10) : 20;
    if (argc < 2 || argc > 3 || count < 1 || count > 99) {
        std::fprintf(stderr, "usage: %s DIRECTORY [frames, 1 to 99]\n", argv[0]);
        return 2;
    }
    const std::string directory = argv[1];
    if (!save(directory + "/test.tmp", "", 0)) return 1;  // before using the camera
    std::remove((directory + "/test.tmp").c_str());

    kinect::useLargeUsbTransfers();
    libfreenect2::setGlobalLogger(libfreenect2::createConsoleLogger(libfreenect2::Logger::Warning));
    Recorder recorder(static_cast<std::size_t>(count));
    libfreenect2::Freenect2 context;
    if (context.enumerateDevices() == 0) {
        std::fprintf(stderr, "no Kinect found\n");
        return 1;
    }
    auto* pipeline = new libfreenect2::DumpPacketPipeline();  // deleted by the device
    libfreenect2::Freenect2Device* device = context.openDefaultDevice(pipeline);
    if (!device) {
        std::fprintf(stderr, "cannot open the Kinect\n");
        return 1;
    }
    device->setColorFrameListener(&recorder);
    device->setIrAndDepthFrameListener(&recorder);
    const bool complete = device->start() && recorder.wait(std::chrono::seconds(20));
    device->stop();

    bool ok = complete;
    if (!complete) {
        std::fprintf(stderr, "only %u depth and %u colour frames arrived\n",
                     static_cast<unsigned>(recorder.depth.size()),
                     static_cast<unsigned>(recorder.color.size()));
    } else {
        std::size_t p0Size = 0, xSize = 0, zSize = 0;
        const unsigned char* p0 = pipeline->getDepthP0Tables(&p0Size);
        const float* x = pipeline->getDepthXTable(&xSize);
        const float* z = pipeline->getDepthZTable(&zSize);
        const std::vector<std::uint16_t> tables = kinect::readP0Tables(p0, p0Size);
        if (tables.empty() || !x || !z || xSize != kPixels || zSize != kPixels) {
            std::fprintf(stderr, "the calibration is missing\n");
            ok = false;
        } else {
            ok = save(directory + "/p0.raw", tables.data(), tables.size() * 2) &&
                 save(directory + "/x.raw", x, kPixels * sizeof(float)) &&
                 save(directory + "/z.raw", z, kPixels * sizeof(float));
            for (std::size_t i = 0; ok && i < recorder.depth.size(); ++i)
                ok = save(directory + numbered("depth", i, "raw"), recorder.depth[i].data(), kDepthSize);
            for (std::size_t i = 0; ok && i < recorder.color.size(); ++i)
                ok = save(directory + numbered("color", i, "jpg"), recorder.color[i].data(),
                          recorder.color[i].size());
            describe(tables);
        }
    }
    device->close();
    if (ok)
        std::printf("saved %u depth and %u colour frames\n", static_cast<unsigned>(recorder.depth.size()),
                    static_cast<unsigned>(recorder.color.size()));
    return ok ? 0 : 1;
}
