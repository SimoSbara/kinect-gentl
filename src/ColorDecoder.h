// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <cstddef>
#include <cstdint>

namespace kinect {

// Decodes the JPEG images of the Kinect directly at half size, much faster than
// decoding all the pixels and averaging them.
class ColorDecoder {
public:
    ColorDecoder();
    ~ColorDecoder();
    ColorDecoder(const ColorDecoder&) = delete;
    ColorDecoder& operator=(const ColorDecoder&) = delete;

    // RGB8, kColorWidth x kColorHeight, mirrored like the functions of
    // Conversion.h. Throws if the image is damaged or has another size.
    void decode(const std::uint8_t* jpeg, std::size_t size, std::uint8_t* dst);

private:
    void* handle_;
};

}  // namespace kinect
