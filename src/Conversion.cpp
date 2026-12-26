// SPDX-License-Identifier: Apache-2.0
#include "Conversion.h"

namespace kinect {
namespace {

template <typename Convert>
void convertRows(const float* src, std::uint8_t* dst, Convert convert) {
    for (std::size_t y = 0; y < kDepthHeight; ++y, src += kDepthWidth) {
        for (std::size_t x = kDepthWidth; x-- > 0; dst += 2) {
            const std::uint32_t value = convert(src[x]);
            dst[0] = static_cast<std::uint8_t>(value);
            dst[1] = static_cast<std::uint8_t>(value >> 8);
        }
    }
}

// The comparison is false for NaN too. `limit` must fit in 16 bits.
std::uint32_t roundOrZero(float value, float limit) {
    return value > 0.0f && value <= limit ? static_cast<std::uint32_t>(value + 0.5f) : 0;
}

}  // namespace

void convertDepth(const float* src, std::uint32_t min, std::uint32_t max, std::uint8_t* dst) {
    convertRows(src, dst, [min, max](float value) {
        const std::uint32_t depth = roundOrZero(value, 65535.0f);
        return depth >= min && depth <= max ? depth : 0;
    });
}

void convertInfrared(const float* src, std::uint8_t* dst) {
    convertRows(src, dst, [](float value) {
        return value > 65535.0f ? 65535u : roundOrZero(value, 65535.0f);
    });
}

void convertColor(const std::uint8_t* src, bool redFirst, std::uint8_t* dst) {
    constexpr std::size_t kStride = 2 * kColorWidth * 4;
    const std::size_t red = redFirst ? 0 : 2;
    for (std::size_t y = 0; y < kColorHeight; ++y, src += 2 * kStride) {
        for (std::size_t x = kColorWidth; x-- > 0; dst += 3) {
            const std::uint8_t* top = src + 8 * x;
            const std::uint8_t* bottom = top + kStride;
            const auto average = [&](std::size_t channel) {
                return static_cast<std::uint8_t>((top[channel] + top[channel + 4] +
                                                  bottom[channel] + bottom[channel + 4] + 2) / 4);
            };
            dst[0] = average(red);
            dst[1] = average(1);
            dst[2] = average(2 - red);
        }
    }
}

}  // namespace kinect
