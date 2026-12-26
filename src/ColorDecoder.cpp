// SPDX-License-Identifier: Apache-2.0
#include "ColorDecoder.h"

#include <stdexcept>
#include <string>
#include <utility>

#include <turbojpeg.h>

#include "Conversion.h"

namespace kinect {

ColorDecoder::ColorDecoder() : handle_(tjInitDecompress()) {
    if (!handle_) throw std::runtime_error("cannot start TurboJPEG");
}

ColorDecoder::~ColorDecoder() { tjDestroy(handle_); }

void ColorDecoder::decode(const std::uint8_t* jpeg, std::size_t size, std::uint8_t* dst) {
    constexpr int kWidth = static_cast<int>(kColorWidth);
    constexpr int kHeight = static_cast<int>(kColorHeight);
    const auto length = static_cast<unsigned long>(size);
    int width = 0, height = 0, subsampling = 0, colorspace = 0;
    if (tjDecompressHeader3(handle_, jpeg, length, &width, &height, &subsampling, &colorspace) != 0)
        throw std::runtime_error(std::string("JPEG: ") + tjGetErrorStr2(handle_));
    if (width != 2 * kWidth || height != 2 * kHeight)
        throw std::runtime_error("unexpected size of the colour image");
    if (tjDecompress2(handle_, jpeg, length, dst, kWidth, 3 * kWidth, kHeight, TJPF_RGB, 0) != 0)
        throw std::runtime_error(std::string("JPEG: ") + tjGetErrorStr2(handle_));

    for (std::size_t y = 0; y < kColorHeight; ++y) {
        std::uint8_t* left = dst + 3 * kColorWidth * y;
        std::uint8_t* right = left + 3 * (kColorWidth - 1);
        for (; left < right; left += 3, right -= 3) {
            std::swap(left[0], right[0]);
            std::swap(left[1], right[1]);
            std::swap(left[2], right[2]);
        }
    }
}

}  // namespace kinect
