// SPDX-License-Identifier: Apache-2.0
// Measures DepthNeon and ColorDecoder on frames saved by record_raw, and compares
// the depth with a plain version of the algorithm of libfreenect2.
//
//   bench_processing DIRECTORY [seconds per test]
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <fstream>
#include <iterator>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "../src/ColorDecoder.h"
#include "../src/Conversion.h"
#include "../src/DepthNeon.h"

namespace {

using kinect::DepthNeon;
constexpr int kWidth = static_cast<int>(DepthNeon::kWidth);
constexpr int kHeight = static_cast<int>(DepthNeon::kHeight);
constexpr std::size_t kPixels = DepthNeon::kPixels;
constexpr float kMin = 1.0f;
constexpr float kMax = 8010.0f;

template <typename T>
bool readFile(const std::string& path, std::size_t count, std::vector<T>& out) {
    std::ifstream file(path, std::ios::binary);
    out.resize(count);
    return file.read(reinterpret_cast<char*>(out.data()),
                     static_cast<std::streamsize>(count * sizeof(T))).good();
}

// ---- The algorithm of libfreenect2, one pixel at a time ----

struct Pixel {
    float a[3], b[3], n[3];
};

struct Tables {
    std::vector<std::uint16_t> p0;
    std::vector<float> x, z, cosine, sine;
};

int sensorValue(const std::uint8_t* packet, int image, int x, int y) {
    const int flipped = 423 - y;
    const int row = flipped < 212 ? flipped + 212 : 423 - flipped;
    const int bit = (x / 4 + x % 4 * 128) * 11;
    const std::uint8_t* p = packet + (image * 424 + row) * 704 + bit / 8;
    const int code = ((p[0] | p[1] << 8 | p[2] << 16) >> bit % 8) & 2047;
    if (code == 1024) {
        return 32767;
    }
    const int magnitude = code & 1023;
    const int exponent = magnitude >> 7;
    const int value = exponent ? (128 + (magnitude & 127)) << (exponent - 1) : magnitude;
    return code & 1024 ? -value : value;
}

void reference(const std::uint8_t* packet, const Tables& t, float* depth, float* infrared) {
    constexpr float kGain[3] = {1.322581f, 1.0f, 1.612903f};
    constexpr float kWeight[9] = {.1069973f, .1131098f, .1069973f, .1131098f, .1195716f,
                                  .1131098f, .1069973f, .1131098f, .1069973f};
    std::vector<Pixel> raw(kPixels);
    std::vector<float> first(kPixels), amplitude(kPixels);
    std::vector<char> smooth(kPixels, 1);
    for (int y = 0, i = 0; y < kHeight; ++y) {
        for (int x = 0; x < kWidth; ++x, ++i) {
            Pixel& p = raw[i];
            float sum = 0;
            for (int f = 0; f < 3; ++f) {
                float v[3] = {};
                for (int k = 0; k < 3 && x > 0 && x < kWidth - 1; ++k) {
                    v[k] = static_cast<float>(sensorValue(packet, 3 * f + k, x, y));
                }
                const bool saturated = v[0] == 32767 || v[1] == 32767 || v[2] == 32767;
                const float c = v[0] - 0.5f * (v[1] + v[2]);
                const float s = 0.8660254f * (v[1] - v[2]);
                const float cosine = t.cosine[f * kPixels + i], sine = t.sine[f * kPixels + i];
                p.a[f] = saturated ? 0 : (c * cosine - s * sine) * kGain[f];
                p.b[f] = saturated ? 0 : -(s * cosine + c * sine) * kGain[f];
                p.n[f] = std::sqrt(p.a[f] * p.a[f] + p.b[f] * p.b[f]);
                sum += saturated ? 65535.0f : p.n[f];
            }
            infrared[i] = std::min(sum / 3 * 0.6666667f * 16, 65535.0f);
        }
    }
    for (int y = 0, i = 0; y < kHeight; ++y) {
        for (int x = 0; x < kWidth; ++x, ++i) {
            const Pixel& p = raw[i];
            float a[3], b[3];
            for (int f = 0; f < 3; ++f) {
                a[f] = p.a[f], b[f] = p.b[f];
                if (y == 0 || y == kHeight - 1 || x == 0 || x == kWidth - 1) {
                    continue;
                }
                const bool weak = p.n[f] < 4.5f;
                float sumA = 0, sumB = 0, sumW = 0, spread = 0;
                for (int k = 0; k < 9; ++k) {
                    const Pixel& q = raw[i + (k / 3 - 1) * kWidth + k % 3 - 1];
                    if (!weak && q.n[f] < 4.5f) {
                        continue;
                    }
                    const float scale = 1 / std::max(p.n[f] * q.n[f], 1e-20f);
                    const float distance =
                        0.5f * (1 - (p.a[f] * q.a[f] + p.b[f] * q.b[f]) * scale);
                    const float w = kWeight[k] * std::exp(weak ? 0 : -1.442695f * 5 * distance);
                    sumA += w * q.a[f], sumB += w * q.b[f], sumW += w, spread += distance;
                }
                a[f] = sumW > 0 ? sumA / sumW : 0;
                b[f] = sumW > 0 ? sumB / sumW : 0;
                smooth[i] = smooth[i] && spread < 2.5f;
            }
            constexpr float kTurn = 6.2831853f;
            float turn[3], strength[3];
            for (int f = 0; f < 3; ++f) {
                const float angle = std::atan2(b[f], a[f]) / kTurn;
                turn[f] = angle < 0 ? angle + 1 : angle;
                strength[f] = std::sqrt(a[f] * a[f] + b[f] * b[f]) * 0.6666667f;
            }
            const float sum = strength[0] + strength[1] + strength[2];
            const float weakest = std::min({strength[0], strength[1], strength[2]});
            const float t0 = turn[0] * 3, t1 = turn[1] * 15, t2 = turn[2] * 2;
            const float t5 = std::floor((t1 - t0) / 3 + 0.5f) * 3 + t0;
            const float t3 = std::fabs(std::fmod(t5 - t2, 2.0f));
            const float extra = t3 > 0.5f && t3 < 1.5f ? 15.0f : 0.0f;
            const float t8 = (std::floor((t5 + extra - t2) * 0.5f + 0.5f) * 2 + t2) * 0.5f;
            const float t6 = (t5 + extra) / 3, t7 = (t1 + extra) / 15;
            const float mean = std::max((t6 + t7 + t8) / 3, 0.0f);
            const float c0 = (t7 * 0.826977f - t8 * 0.110264f) * kTurn;
            const float c1 = (t8 * 0.551318f - t6 * 0.826977f) * kTurn;
            const float c2 = (t6 * 0.110264f - t7 * 0.551318f) * kTurn;
            const float limit = std::min(std::max(12.886637f * std::pow(std::max(weakest, 1e-9f),
                                                                       -0.5330578f), 0.3490659f),
                                         0.6108653f);
            const bool valid = weakest >= 3 && sum >= 10 && mean > 0 && t.z[i] > 0 &&
                               limit * limit >= c0 * c0 + c1 * c1 + c2 * c2;
            const float linear = t.z[i] * mean, path = mean * 2083.333f * 2;
            first[i] = valid ? std::max(linear / (1 - linear * t.x[i] * 90 / (path * path * 8192)),
                                        0.0f) : 0;
            amplitude[i] = sum;
        }
    }
    for (int y = 0, i = 0; y < kHeight; ++y) {
        for (int x = 0; x < kWidth; ++x, ++i) {
            const float d = first[i];
            depth[i] = d >= kMin && d <= kMax ? d : 0;
            if (y == 0 || y == kHeight - 1 || x == 0 || x == kWidth - 1) {
                continue;
            }
            double sum = 0, squares = 0;
            float low = d, high = d;
            for (int k = 0; k < 9; ++k) {
                const int j = i + (k / 3 - 1) * kWidth + k % 3 - 1;
                sum += amplitude[j], squares += double(amplitude[j]) * amplitude[j];
                if (first[j] > 0) {
                    low = std::min(low, first[j]), high = std::max(high, first[j]);
                }
            }
            const double deviation = std::sqrt(std::max(squares * 9 - sum * sum, 0.0)) / 9 /
                                     std::max(sum / 9, 50.0);
            const bool edge = deviation >= 0.05 && d - low > 50 && high - d > 30 &&
                              std::max(d - low, high - d) > 100;
            if (edge || !smooth[i]) {
                depth[i] = 0;
            }
        }
    }
}

// ---- Comparison ----

float percentile(std::vector<float>& values, double p) {
    if (values.empty()) {
        return 0;
    }
    const auto at = values.begin() + static_cast<std::ptrdiff_t>(p * double(values.size() - 1));
    std::nth_element(values.begin(), at, values.end());
    return *at;
}

using Frames = std::vector<std::vector<float>>;

double validPercent(const Frames& frames) {
    std::size_t count = 0;
    for (const auto& frame : frames) {
        count += static_cast<std::size_t>(
            std::count_if(frame.begin(), frame.end(), [](float d) { return d > 0; }));
    }
    return 100.0 * double(count) / double(frames.size() * kPixels);
}

// Median over the image of the standard deviation in time of every pixel.
float noise(const Frames& frames) {
    std::vector<float> deviations;
    for (std::size_t i = 0; i < kPixels; ++i) {
        double sum = 0, squares = 0;
        bool valid = true;
        for (const auto& frame : frames) {
            valid = valid && frame[i] > 0;
            sum += frame[i], squares += double(frame[i]) * frame[i];
        }
        if (valid) {
            const double n = double(frames.size());
            deviations.push_back(float(std::sqrt(std::max(squares / n - sum / n * sum / n, 0.0))));
        }
    }
    return percentile(deviations, 0.5);
}

void compare(const Frames& ours, const Frames& expected) {
    std::vector<float> errors;
    std::size_t wrong = 0;
    for (std::size_t f = 0; f < ours.size(); ++f) {
        for (std::size_t i = 0; i < kPixels; ++i) {
            if (ours[f][i] > 0 && expected[f][i] > 0) {
                errors.push_back(std::fabs(ours[f][i] - expected[f][i]));
                wrong += errors.back() > 300;
            }
        }
    }
    const float median = percentile(errors, 0.5), high = percentile(errors, 0.95);
    std::printf("difference: median %.2f mm, 95%% %.2f mm, wrong laps %zu of %zu\n", median, high,
                wrong, errors.size());
}

// ---- Speed ----

template <typename Function>
void measure(const char* name, DepthNeon& engine, double seconds, std::size_t frames,
             Function function) {
    using Clock = std::chrono::steady_clock;
    for (std::size_t i = 0; i < frames; ++i) {
        function(i);  // warm up
    }
    engine.takeTimes();
    std::vector<float> times;
    const Clock::time_point begin = Clock::now();
    Clock::time_point last = begin;
    while (std::chrono::duration<double>(last - begin).count() < seconds) {
        function(times.size() % frames);
        const Clock::time_point now = Clock::now();
        times.push_back(std::chrono::duration<float, std::milli>(now - last).count());
        last = now;
    }
    const double n = double(times.size());
    const double mean = std::chrono::duration<double, std::milli>(last - begin).count() / n;
    const DepthNeon::Times cpu = engine.takeTimes();
    std::printf("%-9s %u threads: %6.2f ms (median %.2f, 99%% %.2f) = %5.1f Hz | CPU ms: "
                "demodulate %.2f, smooth %.2f, unwrap %.2f, edges %.2f\n",
                name, engine.threads(), mean, percentile(times, 0.5), percentile(times, 0.99),
                1000 / mean, cpu.demodulate / n, cpu.smooth / n, cpu.unwrap / n, cpu.edges / n);
    std::fflush(stdout);
}

void measureColor(const std::string& directory, double seconds) {
    using Clock = std::chrono::steady_clock;
    std::vector<std::vector<char>> images;
    for (int i = 0; i < 100; ++i) {
        char name[32];
        std::snprintf(name, sizeof(name), "color_%02d.jpg", i);
        std::ifstream file(directory + name, std::ios::binary);
        if (!file) break;
        images.emplace_back(std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>());
    }
    if (images.empty()) return;
    kinect::ColorDecoder decoder;
    std::vector<std::uint8_t> pixels(kinect::kColorWidth * kinect::kColorHeight * 3);
    std::size_t count = 0;
    double total = 0;
    const Clock::time_point begin = Clock::now();
    while (total < seconds) {
        const std::vector<char>& image = images[count++ % images.size()];
        decoder.decode(reinterpret_cast<const std::uint8_t*>(image.data()), image.size(),
                       pixels.data());
        total = std::chrono::duration<double>(Clock::now() - begin).count();
    }
    std::printf("color     1 thread:  %6.2f ms = %5.1f Hz\n", 1000 * total / double(count),
                double(count) / total);
}

int run(int argc, char** argv) {
    if (argc < 2) {
        std::fprintf(stderr, "Usage: bench_processing DIRECTORY [seconds per test]\n");
        return 2;
    }
    const std::string directory = std::string(argv[1]) + "/";
    const double seconds = argc > 2 ? std::atof(argv[2]) : 3.0;

    Tables tables;
    if (!readFile(directory + "p0.raw", 3 * kPixels, tables.p0) ||
        !readFile(directory + "x.raw", kPixels, tables.x) ||
        !readFile(directory + "z.raw", kPixels, tables.z)) {
        throw std::runtime_error("cannot read the tables in " + directory);
    }
    for (const std::uint16_t p : tables.p0) {
        const double angle = -p * 0.000031 * 3.14159265358979323846;
        tables.cosine.push_back(float(std::cos(angle)));
        tables.sine.push_back(float(std::sin(angle)));
    }
    std::vector<std::vector<std::uint8_t>> packets;
    for (int i = 0; i < 100; ++i) {
        char name[32];
        std::snprintf(name, sizeof(name), "depth_%02d.raw", i);
        std::vector<std::uint8_t> packet;
        if (!readFile(directory + name, DepthNeon::kPacketSize, packet)) {
            break;
        }
        packets.push_back(std::move(packet));
    }
    if (packets.empty()) {
        throw std::runtime_error("no frames in " + directory);
    }

    const std::size_t count = packets.size();
    const Frames empty(count, std::vector<float>(kPixels));
    Frames expected = empty, expectedInfrared = empty, depth = empty, infrared = empty;
    for (std::size_t i = 0; i < count; ++i) {
        reference(packets[i].data(), tables, expected[i].data(), expectedInfrared[i].data());
    }

    // The result must not depend on the threads, nor on the infrared being asked.
    std::vector<float> other(kPixels), otherInfrared(kPixels);
    for (unsigned threads = 1; threads <= 4; ++threads) {
        DepthNeon engine(tables.p0.data(), tables.x.data(), tables.z.data(), threads);
        for (std::size_t i = 0; i < count; ++i) {
            if (threads == 1) {
                engine.computeDepth(packets[i].data(), kMin, kMax, depth[i].data(),
                                    infrared[i].data());
            }
            engine.computeDepth(packets[i].data(), kMin, kMax, other.data(), nullptr);
            engine.computeInfrared(packets[i].data(), otherInfrared.data());
            if (other != depth[i] || otherInfrared != infrared[i]) {
                throw std::runtime_error("the output changes with the number of threads");
            }
        }
    }

    std::printf("%zu frames\n", count);
    std::printf("libfreenect2: valid %.1f%%, noise %.2f mm\n", validPercent(expected),
                noise(expected));
    std::printf("NEON:         valid %.1f%%, noise %.2f mm\n", validPercent(depth), noise(depth));
    compare(depth, expected);
    float worst = 0;
    for (std::size_t f = 0; f < count; ++f) {
        for (std::size_t i = 0; i < kPixels; ++i) {
            worst = std::max(worst, std::fabs(infrared[f][i] - expectedInfrared[f][i]));
        }
    }
    std::printf("infrared: greatest difference %.2f of 65535\n\n", worst);

    const unsigned cores = std::min(std::max(std::thread::hardware_concurrency(), 1u), 4u);
    for (unsigned threads = 1; threads <= cores; ++threads) {
        DepthNeon engine(tables.p0.data(), tables.x.data(), tables.z.data(), threads);
        measure("depth", engine, seconds, count, [&](std::size_t i) {
            engine.computeDepth(packets[i].data(), kMin, kMax, other.data(), nullptr);
        });
        measure("infrared", engine, seconds, count, [&](std::size_t i) {
            engine.computeInfrared(packets[i].data(), other.data());
        });
    }
    measureColor(directory, seconds);
    return 0;
}

}  // namespace

int main(int argc, char** argv) {
    try {
        return run(argc, argv);
    } catch (const std::exception& error) {
        std::fprintf(stderr, "bench_processing: %s\n", error.what());
        return 1;
    }
}
