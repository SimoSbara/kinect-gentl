// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

namespace kinect {

// From the pixels of libfreenect2 to those of the protocol, little endian.
// Every function mirrors the image: libfreenect2 gives it as seen in a mirror.

constexpr std::size_t kDepthWidth = 512;
constexpr std::size_t kDepthHeight = 424;
constexpr std::size_t kColorWidth = 960;  // half of the sensor
constexpr std::size_t kColorHeight = 540;
constexpr std::size_t kSensorColorWidth = 1920;
constexpr std::size_t kSensorColorHeight = 1080;

// Millimetres. Invalid values and those outside [min, max] become 0.
void convertDepth(const float* src, std::uint32_t min, std::uint32_t max, std::uint8_t* dst);

void convertInfrared(const float* src, std::uint8_t* dst);

// 1920x1080 with 4 bytes per pixel to RGB8, averaging blocks of 2x2 pixels.
void convertColor(const std::uint8_t* src, bool redFirst, std::uint8_t* dst);

// The phase offsets in the answer of the sensor, as given by libfreenect2: three
// tables, one per frequency. Empty if the answer is too short.
std::vector<std::uint16_t> readP0Tables(const std::uint8_t* response, std::size_t size);

}  // namespace kinect
