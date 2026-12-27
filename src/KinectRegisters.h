// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <cstdint>

#include "backend/DeviceRegisters.h"

// Registers of the Kinect, besides the standard ones of the producer. They must
// match xml/kinect.xml, which describes both to the applications.
namespace kinect::reg {

using namespace rgbd::reg;

constexpr std::uint64_t kComponentSelector = 0x1000;  // u32 rw, locked while acquiring
constexpr std::uint64_t kDepthRangeMin = 0x1014;      // u32 rw, millimetres
constexpr std::uint64_t kDepthRangeMax = 0x1018;      // u32 rw, millimetres
constexpr std::uint64_t kFrameRateMilliHz = 0x200C;   // u32 rw

// Values of kComponentSelector (those of the SFNC).
constexpr std::uint32_t kComponentIntensity = 0;
constexpr std::uint32_t kComponentInfrared = 1;
constexpr std::uint32_t kComponentRange = 3;

// PFNC 32-bit pixel formats.
constexpr std::uint32_t kPfncMono16 = 0x01100007;
constexpr std::uint32_t kPfncCoord3D_C16 = 0x011000B8;
constexpr std::uint32_t kPfncRGB8 = 0x02180014;

// Limits, also declared in the XML. Depth values outside
// [kDepthRangeMin, kDepthRangeMax] are streamed as 0, the invalid value.
constexpr std::uint32_t kDepthLimit = 8000;
constexpr std::uint32_t kMinFrameRateMilliHz = 1000;
constexpr std::uint32_t kMaxFrameRateMilliHz = 30000;

}  // namespace kinect::reg
