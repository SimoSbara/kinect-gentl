// SPDX-License-Identifier: Apache-2.0
#include "FrameClock.h"

#include <algorithm>

namespace kinect {
namespace {

constexpr std::uint64_t kTickNs = 125'000;
// Half of the period of the sensor: the frame closest to the due time is sent.
constexpr std::int64_t kToleranceNs = 16'000'000;
// Larger jumps mean that the sensor restarted its numbering.
constexpr std::uint32_t kMaxGap = 300;

}  // namespace

std::uint64_t TimestampExtender::toNanoseconds(std::uint32_t timestamp) {
    if (!started_) {
        started_ = true;
        ticks_ = timestamp;
    } else {
        // The unsigned difference is right across the wrap around. A clock that
        // goes back was restarted: time stands still for one frame.
        const std::uint32_t delta = timestamp - last_;
        if (delta < 0x80000000u) ticks_ += delta;
    }
    last_ = timestamp;
    return ticks_ * kTickNs;
}

void FrameSelector::restart() {
    started_ = false;
    hasDue_ = false;
    nextId_ = 0;
}

void FrameSelector::setRate(std::uint32_t milliHz, bool everyFrame) {
    everyFrame_ = everyFrame;
    period_ = 1'000'000'000'000LL / milliHz;
    hasDue_ = false;
}

bool FrameSelector::select(std::uint32_t sequence, std::uint64_t timestampNs, std::uint64_t& id) {
    const auto time = static_cast<std::int64_t>(timestampNs);
    std::uint32_t steps = started_ ? sequence - lastSequence_ : 1;
    if (steps == 0 || steps > kMaxGap) steps = 1;
    started_ = true;
    lastSequence_ = sequence;

    std::uint64_t missed = steps - 1;
    if (!everyFrame_) {
        if (!hasDue_) due_ = time;
        hasDue_ = true;
        if (time + kToleranceNs < due_) return false;
        // This frame replaces a lost one that was due less than a period ago.
        // Without lost frames, a late one only means that the sensor is slower.
        const std::int64_t late = steps > 1 ? (time + kToleranceNs - due_) / period_ : 0;
        missed = static_cast<std::uint64_t>(late);
        // After a pause of the sensor, do not catch up with a burst.
        due_ = std::max(due_ + (late + 1) * period_, time);
    }
    nextId_ += missed;
    id = nextId_++;
    return true;
}

}  // namespace kinect
