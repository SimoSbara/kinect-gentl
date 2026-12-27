// SPDX-License-Identifier: Apache-2.0
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <initializer_list>
#include <limits>
#include <string>
#include <vector>

#include "Conversion.h"
#include "FrameClock.h"
#include "UsbAddress.h"

using namespace kinect;

namespace {

int failures = 0;

#define CHECK(condition)                                                   \
    do {                                                                   \
        if (!(condition)) {                                                \
            std::printf("%s:%d: %s\n", __FILE__, __LINE__, #condition);    \
            ++failures;                                                    \
        }                                                                  \
    } while (false)

// Pixel `x` of the first source row, read from the mirrored image.
unsigned at(const std::vector<std::uint8_t>& image, std::size_t x) {
    const std::size_t i = 2 * (kDepthWidth - 1 - x);
    return image[i] + 256u * image[i + 1];
}

void testDepthAndInfrared() {
    std::vector<float> src(kDepthWidth * kDepthHeight, 1000.0f);
    std::vector<std::uint8_t> dst(src.size() * 2);
    const float inf = std::numeric_limits<float>::infinity();
    const float values[] = {1234.4f, 1234.6f, NAN, inf, -inf, -5.0f, 0.0f, 499.0f, 500.0f, 4000.0f,
                            4001.0f, 1e9f, 65535.0f};
    std::copy(std::begin(values), std::end(values), src.begin());

    convertDepth(src.data(), 500, 4000, dst.data());
    const unsigned depth[] = {1234, 1235, 0, 0, 0, 0, 0, 0, 500, 4000, 0, 0, 0, 1000};
    for (std::size_t x = 0; x < std::size(depth); ++x) CHECK(at(dst, x) == depth[x]);

    convertInfrared(src.data(), dst.data());
    const unsigned infrared[] = {1234, 1235, 0, 65535, 0, 0, 0, 499, 500, 4000, 4001, 65535, 65535};
    for (std::size_t x = 0; x < std::size(infrared); ++x) CHECK(at(dst, x) == infrared[x]);
}

void testP0Tables() {
    constexpr std::size_t kPixels = kDepthWidth * kDepthHeight;
    std::vector<std::uint8_t> response(32 + 3 * (2 * kPixels + 4), 0);
    for (std::size_t table = 0; table < 3; ++table) {
        const std::size_t first = 34 + table * (2 * kPixels + 4);
        response[first] = static_cast<std::uint8_t>(table + 1);
        response[first + 2 * kPixels - 1] = static_cast<std::uint8_t>(table + 4);
    }
    const std::vector<std::uint16_t> tables = readP0Tables(response.data(), response.size());
    CHECK(tables.size() == 3 * kPixels);
    for (std::size_t table = 0; table < 3 && !tables.empty(); ++table) {
        CHECK(tables[table * kPixels] == table + 1);
        CHECK(tables[(table + 1) * kPixels - 1] == (table + 4) << 8);
    }
    CHECK(readP0Tables(response.data(), response.size() - 3).empty());
    CHECK(readP0Tables(nullptr, response.size()).empty());
}

void testColor() {
    std::vector<std::uint8_t> src(1920 * 1080 * 4, 0);
    // The top left block, in BGRX: blue 10, green 20, red 0..120.
    const std::size_t block[] = {0, 4, 1920 * 4, 1920 * 4 + 4};
    for (std::size_t i = 0; i < 4; ++i) {
        src[block[i]] = 10;
        src[block[i] + 1] = 20;
        src[block[i] + 2] = static_cast<std::uint8_t>(40 * i);
    }
    std::vector<std::uint8_t> dst(kColorWidth * kColorHeight * 3, 1);
    const std::uint8_t* pixel = dst.data() + 3 * (kColorWidth - 1);
    convertColor(src.data(), false, dst.data());
    CHECK(pixel[0] == 60 && pixel[1] == 20 && pixel[2] == 10);
    CHECK(dst.front() == 0 && dst.back() == 0);
    convertColor(src.data(), true, dst.data());
    CHECK(pixel[0] == 10 && pixel[1] == 20 && pixel[2] == 60);
}

void testTimestamps() {
    TimestampExtender extender;
    const std::uint64_t first = extender.toNanoseconds(0xFFFFFFF0u);
    CHECK(first == 0xFFFFFFF0ull * 125000);
    CHECK(extender.toNanoseconds(0xFFFFFFF0u + 266) == first + 266 * 125000ull);
    const std::uint64_t before = extender.toNanoseconds(5000);
    CHECK(extender.toNanoseconds(10) == before);  // the sensor was restarted
    CHECK(extender.toNanoseconds(276) == before + 266 * 125000ull);
}

struct Result {
    int sent = 0;
    std::uint64_t lastId = 0;
    int gaps = 0;
};

// Ten seconds of a sensor at 30 Hz that loses the last `burst` frames of every
// `loseEvery`.
Result simulate(std::uint32_t milliHz, bool everyFrame, int loseEvery, int burst = 1) {
    FrameSelector selector;
    selector.setRate(milliHz, everyFrame);
    Result result;
    for (int i = 0; i < 300; ++i) {
        if (loseEvery && i % loseEvery >= loseEvery - burst) continue;
        std::uint64_t id = 0;
        const std::uint64_t jitter = i % 3 * 1'000'000ull;
        if (!selector.select(1000u + i, i * 33'333'333ull + jitter, id)) continue;
        if (result.sent++ && id != result.lastId + 1) ++result.gaps;
        result.lastId = id;
    }
    return result;
}

void testSelector() {
    Result r = simulate(30000, true, 0);
    CHECK(r.sent == 300 && r.gaps == 0 && r.lastId == 299);
    r = simulate(30000, true, 50);  // the last frame is lost too
    CHECK(r.sent == 294 && r.gaps == 5 && r.lastId == 298);
    for (int hz : {1, 7, 10, 15, 20, 29}) {  // lowering the rate leaves no gaps
        r = simulate(1000 * hz, false, 0);
        CHECK(std::abs(r.sent - 10 * hz) <= 1);
        CHECK(r.gaps == 0);
    }
    r = simulate(10000, false, 7);  // the next frame replaces a lost one
    CHECK(r.gaps == 0 && std::abs(r.sent - 100) <= 1);
    r = simulate(10000, false, 60, 12);  // but not after a long pause
    CHECK(r.gaps == 4 && r.sent < 90 && r.lastId >= 94 && r.lastId <= 100);
}

void testUsbAddress() {
    namespace fs = std::filesystem;
    const fs::path root = fs::temp_directory_path() / "kinect_gentl_test_usb";
    const auto add = [&](const char* name, std::initializer_list<const char*> values) {
        fs::create_directories(root / name);
        auto value = values.begin();
        for (const char* file : {"idVendor", "serial", "busnum", "devnum"})
            std::ofstream(root / name / file) << *value++ << '\n';
    };
    fs::remove_all(root);
    const std::string path = root.string();
    CHECK(kinect::findUsbAddress("123", path.c_str()).empty());  // no such folder
    add("1-1", {"05e3", "123", "1", "2"});  // another vendor
    add("2-1", {"045e", "999", "2", "2"});  // another Kinect
    fs::create_directories(root / "2-0.interface");  // an interface: it has no such files
    CHECK(kinect::findUsbAddress("123", path.c_str()).empty());
    add("2-1.1", {"045e", "123", "2", "3"});
    CHECK(kinect::findUsbAddress("123", path.c_str()) == "2-3");
    add("2-1.1", {"045e", "123", "2", "4"});  // plugged in again
    CHECK(kinect::findUsbAddress("123", path.c_str()) == "2-4");
    fs::remove_all(root);
}

}  // namespace

int main() {
    testUsbAddress();
    testDepthAndInfrared();
    testP0Tables();
    testColor();
    testTimestamps();
    testSelector();
    if (failures == 0) std::printf("all passed\n");
    return failures == 0 ? 0 : 1;
}
