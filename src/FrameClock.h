// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <cstdint>

namespace kinect {

// Extends the 32-bit timestamps of the Kinect, in units of 0.125 ms, which wrap
// around after 149 hours, to 64-bit nanoseconds.
class TimestampExtender {
public:
    std::uint64_t toNanoseconds(std::uint32_t timestamp);

private:
    bool started_ = false;
    std::uint32_t last_ = 0;
    std::uint64_t ticks_ = 0;
};

// Chooses the frames to send at the requested rate and numbers them. Frames
// dropped to lower the rate use no number; frames lost on the way from the
// sensor do, so that the client sees a gap, unless the next one replaces them.
class FrameSelector {
public:
    void restart();
    void setRate(std::uint32_t milliHz, bool everyFrame);

    // Returns true if the frame must be sent as number `id`.
    bool select(std::uint32_t sequence, std::uint64_t timestampNs, std::uint64_t& id);

private:
    bool everyFrame_ = true;
    std::int64_t period_ = 0;
    bool hasDue_ = false;
    std::int64_t due_ = 0;
    bool started_ = false;
    std::uint32_t lastSequence_ = 0;
    std::uint64_t nextId_ = 0;
};

}  // namespace kinect
