// SPDX-License-Identifier: Apache-2.0
//
// The algorithm and its constants come from libfreenect2, rewritten and changed:
// Copyright (c) 2014 individual OpenKinect contributors, see
// third_party/libfreenect2/CONTRIB. Used under the Apache License 2.0.
#include "DepthNeon.h"

#include <arm_neon.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>

namespace kinect {
namespace {

constexpr std::size_t kWidth = DepthNeon::kWidth;
constexpr std::size_t kHeight = DepthNeon::kHeight;
constexpr std::size_t kRowBytes = kWidth * 11 / 8;
constexpr std::size_t kImageBytes = kRowBytes * kHeight;
constexpr std::size_t kPad = 4;  // zeros on both sides of a row
constexpr std::size_t kStride = kWidth + 2 * kPad;

constexpr int kFrequencies = 3;
constexpr float kGain[kFrequencies] = {1.322581f, 1.0f, 1.612903f};
constexpr float kAmplitude = 0.6666667f;
constexpr float kInfraredGain = kAmplitude * 16.0f / 3.0f;
constexpr float kSaturated = 1e5f;  // more than any true amplitude

// Vectors a, b are integers with this many fraction bits.
constexpr int kFractionBits = 4;
constexpr float kOne = 1 << kFractionBits;

constexpr float kMinAmplitude = 3.0f;      // of the weakest frequency
constexpr float kMinAmplitudeSum = 10.0f;  // of the three together
constexpr float kMinCoherence = 0.75f;     // |sum of vectors| / sum of |vectors|

using Clock = std::chrono::steady_clock;

double lap(Clock::time_point& last) {
    const Clock::time_point now = Clock::now();
    const double ms = std::chrono::duration<double, std::milli>(now - last).count();
    last = now;
    return ms;
}

// The sensor sends the rows from the middle outwards.
std::size_t packetRow(std::size_t y) {
    const std::size_t flipped = kHeight - 1 - y;
    return flipped < kHeight / 2 ? flipped + kHeight / 2 : kHeight - 1 - flipped;
}

// A row of the packet holds the pixels 0, 4, 8..., then 1, 5, 9... and so on.
std::size_t packetColumn(std::size_t x) {
    return x / 4 + x % 4 * (kWidth / 4);
}

// Eight pixels from 11 bytes. Reads 16 bytes.
inline uint16x8_t unpack(const std::uint8_t* src) {
    alignas(16) static constexpr std::uint8_t kLow[16] = {0, 1, 1, 2, 2, 3, 4, 5,
                                                          5, 6, 6, 7, 8, 9, 9, 10};
    alignas(16) static constexpr std::uint8_t kHigh[16] = {
        255, 255, 255, 255, 4, 255, 255, 255, 255, 255, 8, 255, 255, 255, 255, 255};
    alignas(16) static constexpr std::int16_t kDown[8] = {0, -3, -6, -1, -4, -7, -2, -5};
    alignas(16) static constexpr std::int16_t kUp[8] = {0, 0, 10, 0, 0, 9, 0, 0};
    const uint8x16_t bytes = vld1q_u8(src);
    const uint16x8_t low = vreinterpretq_u16_u8(vqtbl1q_u8(bytes, vld1q_u8(kLow)));
    const uint16x8_t high = vreinterpretq_u16_u8(vqtbl1q_u8(bytes, vld1q_u8(kHigh)));
    return vandq_u16(vorrq_u16(vshlq_u16(low, vld1q_s16(kDown)), vshlq_u16(high, vld1q_s16(kUp))),
                     vdupq_n_u16(0x7ff));
}

// The sensor compresses its values like a small float: 1 bit of sign, 3 of
// exponent, 7 of mantissa. "Minus zero" marks a saturated pixel and gives 0.
inline int16x8_t expand(uint16x8_t code) {
    const int16x8_t exponent = vreinterpretq_s16_u16(
        vandq_u16(vshrq_n_u16(code, 7), vdupq_n_u16(7)));
    const uint16x8_t normal = vcgtq_s16(exponent, vdupq_n_s16(0));
    const uint16x8_t mantissa = vorrq_u16(vandq_u16(code, vdupq_n_u16(127)),
                                          vandq_u16(normal, vdupq_n_u16(128)));
    const int16x8_t shift = vaddq_s16(exponent, vreinterpretq_s16_u16(normal));
    const int16x8_t value = vreinterpretq_s16_u16(vshlq_u16(mantissa, shift));
    const int16x8_t sign = vshrq_n_s16(vreinterpretq_s16_u16(vshlq_n_u16(code, 5)), 15);
    return vsubq_s16(veorq_s16(value, sign), sign);
}

inline float32x4_t length(float32x4_t x, float32x4_t y) {
    return vsqrtq_f32(vfmaq_f32(vmulq_f32(x, x), y, y));
}

inline float32x4_t length(int32x4_t x, int32x4_t y) {
    return length(vcvtq_f32_s32(x), vcvtq_f32_s32(y));
}

// atan2 in turns, from 0 to 1. The error is below 0.0002 degrees.
inline float32x4_t turns(float32x4_t y, float32x4_t x) {
    const float32x4_t ax = vabsq_f32(x);
    const float32x4_t ay = vabsq_f32(y);
    const float32x4_t large = vmaxq_f32(vmaxq_f32(ax, ay), vdupq_n_f32(1e-9f));
    const float32x4_t t = vdivq_f32(vminq_f32(ax, ay), large);
    const float32x4_t t2 = vmulq_f32(t, t);
    float32x4_t p = vdupq_n_f32(-0.00186508968f);
    p = vfmaq_f32(vdupq_n_f32(0.0083789013f), p, t2);
    p = vfmaq_f32(vdupq_n_f32(-0.0185296698f), p, t2);
    p = vfmaq_f32(vdupq_n_f32(0.030802831f), p, t2);
    p = vfmaq_f32(vdupq_n_f32(-0.0529385541f), p, t2);
    p = vfmaq_f32(vdupq_n_f32(0.159151317f), p, t2);
    p = vmulq_f32(p, t);
    p = vbslq_f32(vcgtq_f32(ay, ax), vsubq_f32(vdupq_n_f32(0.25f), p), p);
    p = vbslq_f32(vcltzq_f32(x), vsubq_f32(vdupq_n_f32(0.5f), p), p);
    return vbslq_f32(vcltzq_f32(y), vsubq_f32(vdupq_n_f32(1.0f), p), p);
}

struct Vectors {
    int32x4_t a[2];
    int32x4_t b[2];
};

// The table holds cos, sin, cos*sqrt(3)/2 and sin*sqrt(3)/2:
//   a =  v0 cos - (v1 + v2) cos/2 - (v1 - v2) sin*sqrt(3)/2
//   b = -v0 sin + (v1 + v2) sin/2 - (v1 - v2) cos*sqrt(3)/2
inline Vectors rotate(const int16x8_t v[3], const std::int16_t* table) {
    const int16x8_t cosine = vld1q_s16(table);
    const int16x8_t sine = vld1q_s16(table + 8);
    const int16x8_t cosine3 = vld1q_s16(table + 16);
    const int16x8_t sine3 = vld1q_s16(table + 24);
    const int16x8_t cosineHalf = vshrq_n_s16(cosine, 1);
    const int16x8_t sineHalf = vshrq_n_s16(sine, 1);
    const int16x8_t sum = vaddq_s16(v[1], v[2]);
    const int16x8_t difference = vsubq_s16(v[1], v[2]);
    constexpr int kShift = 14 - kFractionBits;

    Vectors out;
    int32x4_t t = vmull_s16(vget_low_s16(v[0]), vget_low_s16(cosine));
    t = vmlsl_s16(t, vget_low_s16(sum), vget_low_s16(cosineHalf));
    t = vmlsl_s16(t, vget_low_s16(difference), vget_low_s16(sine3));
    out.a[0] = vrshrq_n_s32(t, kShift);
    t = vmull_high_s16(v[0], cosine);
    t = vmlsl_high_s16(t, sum, cosineHalf);
    t = vmlsl_high_s16(t, difference, sine3);
    out.a[1] = vrshrq_n_s32(t, kShift);

    t = vmull_s16(vget_low_s16(sum), vget_low_s16(sineHalf));
    t = vmlsl_s16(t, vget_low_s16(v[0]), vget_low_s16(sine));
    t = vmlsl_s16(t, vget_low_s16(difference), vget_low_s16(cosine3));
    out.b[0] = vrshrq_n_s32(t, kShift);
    t = vmull_high_s16(sum, sineHalf);
    t = vmlsl_high_s16(t, v[0], sine);
    t = vmlsl_high_s16(t, difference, cosine3);
    out.b[1] = vrshrq_n_s32(t, kShift);
    return out;
}

// Eight pixels of the three images of a frequency, and where one is saturated.
inline uint16x8_t load(const std::uint8_t* const images[3], std::size_t offset, int16x8_t v[3]) {
    uint16x8_t saturated = vdupq_n_u16(0);
    for (int i = 0; i < 3; ++i) {
        const uint16x8_t code = unpack(images[i] + offset);
        saturated = vorrq_u16(saturated, vceqq_u16(code, vdupq_n_u16(1024)));
        v[i] = expand(code);
    }
    return saturated;
}

// Rows of one frequency with the pixels in their final order.
struct Row {
    alignas(16) std::int32_t a[kStride];
    alignas(16) std::int32_t b[kStride];
    alignas(16) float length[kStride];
};

// The first and the last column of the sensor are not valid.
template <typename T>
void clearSides(T* row) {
    row[kPad] = 0;
    row[kPad + kWidth - 1] = 0;
}

void demodulate(const std::uint8_t* const images[3], const std::int16_t* table, Row& row) {
    constexpr std::size_t kBlock = kRowBytes / 4;
    const float32x4_t unit = vdupq_n_f32(1.0f / kOne);
    for (std::size_t i = 0; i < kWidth / 4; i += 8, table += 4 * 4 * 8) {
        int32x4x4_t a[2];
        int32x4x4_t b[2];
        float32x4x4_t n[2];
        const std::size_t offset = i / 8 * 11;
        // Unrolled by the compiler: the index of val[] is a constant then.
        for (int block = 0; block < 4; ++block) {
            int16x8_t v[3];
            const uint16x8_t saturated =
                load(images, offset + static_cast<std::size_t>(block) * kBlock, v);
            const Vectors r = rotate(v, table + block * 4 * 8);
            const uint32x4_t mask[2] = {
                vreinterpretq_u32_s32(vmovl_s16(vreinterpret_s16_u16(vget_low_u16(saturated)))),
                vreinterpretq_u32_s32(vmovl_high_s16(vreinterpretq_s16_u16(saturated)))};
            for (int half = 0; half < 2; ++half) {
                a[half].val[block] = vbicq_s32(r.a[half], vreinterpretq_s32_u32(mask[half]));
                b[half].val[block] = vbicq_s32(r.b[half], vreinterpretq_s32_u32(mask[half]));
                n[half].val[block] =
                    vbslq_f32(mask[half], vdupq_n_f32(kSaturated),
                              vmulq_f32(length(r.a[half], r.b[half]), unit));
            }
        }
        for (std::size_t half = 0; half < 2; ++half) {
            const std::size_t x = kPad + 4 * i + 16 * half;
            vst4q_s32(row.a + x, a[half]);
            vst4q_s32(row.b + x, b[half]);
            vst4q_f32(row.length + x, n[half]);
        }
    }
    clearSides(row.a);
    clearSides(row.b);
    clearSides(row.length);
}

// Sum of three neighbours, in place. The pads of the row must be zeros.
void sumAcross(Row& row) {
    int32x4_t lastA = vdupq_n_s32(0);
    int32x4_t lastB = vdupq_n_s32(0);
    float32x4_t lastN = vdupq_n_f32(0);
    int32x4_t a = vld1q_s32(row.a + kPad);
    int32x4_t b = vld1q_s32(row.b + kPad);
    float32x4_t n = vld1q_f32(row.length + kPad);
    for (std::size_t x = kPad; x < kPad + kWidth; x += 4) {
        const int32x4_t nextA = vld1q_s32(row.a + x + 4);
        const int32x4_t nextB = vld1q_s32(row.b + x + 4);
        const float32x4_t nextN = vld1q_f32(row.length + x + 4);
        vst1q_s32(row.a + x, vaddq_s32(vaddq_s32(vextq_s32(lastA, a, 3), a), vextq_s32(a, nextA, 1)));
        vst1q_s32(row.b + x, vaddq_s32(vaddq_s32(vextq_s32(lastB, b, 3), b), vextq_s32(b, nextB, 1)));
        vst1q_f32(row.length + x,
                  vaddq_f32(vaddq_f32(vextq_f32(lastN, n, 3), n), vextq_f32(n, nextN, 1)));
        lastA = a, lastB = b, lastN = n;
        a = nextA, b = nextB, n = nextN;
    }
}

// Mean of the unfiltered amplitudes, as libfreenect2.
void infraredRow(const Row rows[kFrequencies], float* dst) {
    const float32x4_t limit = vdupq_n_f32(65535.0f);
    for (std::size_t x = 0; x < kWidth; x += 4) {
        float32x4_t sum = vmulq_n_f32(vld1q_f32(rows[0].length + kPad + x), kGain[0] * kInfraredGain);
        sum = vfmaq_n_f32(sum, vld1q_f32(rows[1].length + kPad + x), kGain[1] * kInfraredGain);
        sum = vfmaq_n_f32(sum, vld1q_f32(rows[2].length + kPad + x), kGain[2] * kInfraredGain);
        vst1q_f32(dst + x, vminq_f32(sum, limit));
    }
}

// Sums of 3x3 vectors to depth in millimetres. It is negative where the
// vectors disagree: the edge filter still needs it for the neighbours.
void unwrapRow(const Row* const rows[3][kFrequencies], const float* scale, const float* offset,
               float* depth, float* amplitude) {
    const float32x4_t half = vdupq_n_f32(0.5f);
    const float32x4_t zero = vdupq_n_f32(0.0f);
    for (std::size_t x = 0; x < kWidth; x += 4) {
        float32x4_t phase[kFrequencies];
        float32x4_t strength[kFrequencies];
        uint32x4_t coherent = vdupq_n_u32(~0u);
        for (int f = 0; f < kFrequencies; ++f) {
            const std::size_t i = kPad + x;
            const float32x4_t a = vcvtq_f32_s32(
                vaddq_s32(vaddq_s32(vld1q_s32(rows[0][f]->a + i), vld1q_s32(rows[1][f]->a + i)),
                          vld1q_s32(rows[2][f]->a + i)));
            const float32x4_t b = vcvtq_f32_s32(
                vaddq_s32(vaddq_s32(vld1q_s32(rows[0][f]->b + i), vld1q_s32(rows[1][f]->b + i)),
                          vld1q_s32(rows[2][f]->b + i)));
            const float32x4_t n = vaddq_f32(vaddq_f32(vld1q_f32(rows[0][f]->length + i),
                                                      vld1q_f32(rows[1][f]->length + i)),
                                            vld1q_f32(rows[2][f]->length + i));
            const float32x4_t l = length(a, b);
            coherent = vandq_u32(coherent, vcgtq_f32(l, vmulq_n_f32(n, kMinCoherence * kOne)));
            strength[f] = vmulq_n_f32(l, kGain[f] * kAmplitude / (9.0f * kOne));
            phase[f] = turns(b, a);
        }

        // Laps of each frequency, on a scale where 15 is the longest range.
        const float32x4_t t0 = vmulq_n_f32(phase[0], 3.0f);
        const float32x4_t t1 = vmulq_n_f32(phase[1], 15.0f);
        const float32x4_t t2 = vmulq_n_f32(phase[2], 2.0f);
        // The 16 MHz has no ambiguity in the first lap: it counts the others.
        const float32x4_t t5 = vfmaq_n_f32(
            t0, vrndmq_f32(vfmaq_n_f32(half, vsubq_f32(t1, t0), 1.0f / 3.0f)), 3.0f);
        // The 120 MHz tells whether there is a second lap.
        float32x4_t t3 = vsubq_f32(t5, t2);
        t3 = vabsq_f32(vfmsq_n_f32(t3, vrndq_f32(vmulq_n_f32(t3, 0.5f)), 2.0f));
        const uint32x4_t second = vandq_u32(vcgtq_f32(t3, half), vcltq_f32(t3, vdupq_n_f32(1.5f)));
        const float32x4_t extra =
            vreinterpretq_f32_u32(vandq_u32(second, vreinterpretq_u32_f32(vdupq_n_f32(15.0f))));
        const float32x4_t t6 = vaddq_f32(t5, extra);
        const float32x4_t t7 = vaddq_f32(t1, extra);
        const float32x4_t t8 = vaddq_f32(
            vmulq_n_f32(t2, 0.5f), vrndmq_f32(vfmaq_f32(half, vsubq_f32(t6, t2), half)));
        const float32x4_t u0 = vmulq_n_f32(t6, 1.0f / 3.0f);
        const float32x4_t u1 = vmulq_n_f32(t7, 1.0f / 15.0f);
        const float32x4_t mean = vmulq_n_f32(vaddq_f32(vaddq_f32(t8, u0), u1), 1.0f / 3.0f);

        // The three distances must agree, the more so the stronger the signal.
        constexpr float kTurn = 6.2831853f;
        const float32x4_t c0 = vfmsq_n_f32(vmulq_n_f32(u1, 0.826977f * kTurn), t8, 0.110264f * kTurn);
        const float32x4_t c1 = vfmsq_n_f32(vmulq_n_f32(t8, 0.551318f * kTurn), u0, 0.826977f * kTurn);
        const float32x4_t c2 = vfmsq_n_f32(vmulq_n_f32(u0, 0.110264f * kTurn), u1, 0.551318f * kTurn);
        const float32x4_t error =
            vfmaq_f32(vfmaq_f32(vmulq_f32(c0, c0), c1, c1), c2, c2);
        const float32x4_t weakest = vminq_f32(vminq_f32(strength[0], strength[1]), strength[2]);
        const float32x4_t sum = vaddq_f32(vaddq_f32(strength[0], strength[1]), strength[2]);
        // libfreenect2 allows (12.886 * weakest^-0.533)^2 between two limits.
        // There, a parabola of 1 / weakest stays within 0.12%.
        const float32x4_t r = vdivq_f32(vdupq_n_f32(1.0f), vmaxq_f32(weakest, vdupq_n_f32(1.0f)));
        float32x4_t allowed = vfmaq_f32(vdupq_n_f32(109.827832f), vdupq_n_f32(1833.80519f), r);
        allowed = vfmaq_f32(vdupq_n_f32(-0.00674577101f), allowed, r);
        allowed = vminq_f32(vmaxq_f32(allowed, vdupq_n_f32(0.121847f)), vdupq_n_f32(0.37315641f));

        uint32x4_t valid = vandq_u32(vcgeq_f32(allowed, error), vcgtq_f32(mean, zero));
        valid = vandq_u32(valid, vcgeq_f32(weakest, vdupq_n_f32(kMinAmplitude)));
        valid = vandq_u32(valid, vcgeq_f32(sum, vdupq_n_f32(kMinAmplitudeSum)));

        // z mean / (1 - z x c / mean), without the second division.
        const float32x4_t distance =
            vdivq_f32(vmulq_f32(vmulq_f32(vld1q_f32(scale + x), mean), mean),
                      vsubq_f32(mean, vld1q_f32(offset + x)));
        float32x4_t out = vmaxq_f32(distance, zero);
        out = vbslq_f32(coherent, out, vnegq_f32(out));
        out = vreinterpretq_f32_u32(vandq_u32(vreinterpretq_u32_f32(out), valid));
        vst1q_f32(depth + x, out);
        vst1q_f32(amplitude + x, sum);
    }
}

constexpr float kFar = 1e9f;

// Column sums and extremes of three rows, then the 3x3 decision.
struct Columns {
    alignas(16) float sum[kStride];
    alignas(16) float squares[kStride];
    alignas(16) float low[kStride];
    alignas(16) float high[kStride];
};

inline float32x4_t before(const float* p) { return vld1q_f32(p - 1); }
inline float32x4_t after(const float* p) { return vld1q_f32(p + 1); }

void edgeRow(const float* depth, const float* amplitude, float min, float max, Columns& c,
             float* dst) {
    const float32x4_t zero = vdupq_n_f32(0.0f);
    const float32x4_t farAway = vdupq_n_f32(kFar);
    for (std::size_t x = 0; x < kWidth; x += 4) {
        float32x4_t sum = zero;
        float32x4_t squares = zero;
        float32x4_t low = farAway;
        float32x4_t high = zero;
        for (std::ptrdiff_t dy = -1; dy <= 1; ++dy) {
            const std::ptrdiff_t at = static_cast<std::ptrdiff_t>(x) + dy * static_cast<std::ptrdiff_t>(kWidth);
            const float32x4_t s = vld1q_f32(amplitude + at);
            const float32x4_t d = vabsq_f32(vld1q_f32(depth + at));
            sum = vaddq_f32(sum, s);
            squares = vfmaq_f32(squares, s, s);
            low = vminq_f32(low, vbslq_f32(vcgtq_f32(d, zero), d, farAway));
            high = vmaxq_f32(high, d);
        }
        vst1q_f32(c.sum + kPad + x, sum);
        vst1q_f32(c.squares + kPad + x, squares);
        vst1q_f32(c.low + kPad + x, low);
        vst1q_f32(c.high + kPad + x, high);
    }
    for (std::size_t x = 0; x < kWidth; x += 4) {
        const float* s = c.sum + kPad + x;
        const float* q = c.squares + kPad + x;
        const float* l = c.low + kPad + x;
        const float* h = c.high + kPad + x;
        const float32x4_t sum = vaddq_f32(vaddq_f32(before(s), vld1q_f32(s)), after(s));
        const float32x4_t squares = vaddq_f32(vaddq_f32(before(q), vld1q_f32(q)), after(q));
        const float32x4_t low = vminq_f32(vminq_f32(before(l), vld1q_f32(l)), after(l));
        const float32x4_t high = vmaxq_f32(vmaxq_f32(before(h), vld1q_f32(h)), after(h));
        const float32x4_t d = vld1q_f32(depth + x);

        // An edge: the amplitude varies by 5% and the depth jumps.
        const float32x4_t variance = vfmsq_f32(vmulq_n_f32(squares, 9.0f), sum, sum);
        const float32x4_t limit = vmulq_n_f32(vmaxq_f32(sum, vdupq_n_f32(450.0f)), 0.05f);
        const float32x4_t back = vsubq_f32(d, low);
        const float32x4_t ahead = vsubq_f32(high, d);
        uint32x4_t edge = vcgeq_f32(variance, vmulq_f32(limit, limit));
        edge = vandq_u32(edge, vcgtq_f32(back, vdupq_n_f32(50.0f)));
        edge = vandq_u32(edge, vcgtq_f32(ahead, vdupq_n_f32(30.0f)));
        edge = vandq_u32(edge, vcgtq_f32(vmaxq_f32(back, ahead), vdupq_n_f32(100.0f)));

        uint32x4_t keep = vandq_u32(vcgeq_f32(d, vdupq_n_f32(min)), vcleq_f32(d, vdupq_n_f32(max)));
        keep = vandq_u32(vbicq_u32(keep, edge), vcgtq_f32(d, zero));
        vst1q_f32(dst + x, vreinterpretq_f32_u32(vandq_u32(vreinterpretq_u32_f32(d), keep)));
    }
}

}  // namespace

struct DepthNeon::Worker {
    // The last three rows, for each frequency.
    std::vector<Row> rows = std::vector<Row>(3 * kFrequencies);
    std::vector<Columns> columns = std::vector<Columns>(1);
    Times times;
};

DepthNeon::DepthNeon(const std::uint16_t* p0, const float* x, const float* z, unsigned threads)
    : count_(std::min(std::max(threads, 1u), 64u)),
      rotation_(kPixels * kFrequencies * 4),
      scale_(kPixels),
      offset_(kPixels),
      rawDepth_(kPixels),
      amplitude_(kPixels),
      workers_(count_) {
    // Groups of eight pixels as they come from the sensor, block by block.
    constexpr double kPi = 3.14159265358979323846;
    constexpr double kStep = 0.000031 * kPi;
    constexpr double kFixed = 1 << 14;
    for (std::size_t f = 0; f < kFrequencies; ++f) {
        for (std::size_t y = 0; y < kHeight; ++y) {
            std::int16_t* row = rotation_.data() + (y * kFrequencies + f) * kWidth * 4;
            for (std::size_t column = 0; column < kWidth; ++column) {
                const std::size_t slot = packetColumn(column);
                const std::size_t block = slot / (kWidth / 4);
                const std::size_t i = slot % (kWidth / 4);
                std::int16_t* group = row + (i / 8 * 4 + block) * 4 * 8 + i % 8;
                const double p = -kStep * p0[(f * kHeight + y) * kWidth + column];
                const double values[4] = {std::cos(p), std::sin(p), std::cos(p) * std::sqrt(0.75),
                                          std::sin(p) * std::sqrt(0.75)};
                for (std::size_t k = 0; k < 4; ++k) {
                    group[k * 8] = static_cast<std::int16_t>(std::lround(values[k] * kFixed));
                }
            }
        }
    }
    constexpr double kTurnToMillimetres = 2083.333 * 2;
    for (std::size_t i = 0; i < kPixels; ++i) {
        const double c = 90.0 / (kTurnToMillimetres * kTurnToMillimetres * 8192.0);
        scale_[i] = std::max(z[i], 0.0f);
        offset_[i] = static_cast<float>(scale_[i] * x[i] * c);
    }
    for (unsigned i = 1; i < count_; ++i) {
        pool_.emplace_back([this, i] { loop(i); });
    }
}

DepthNeon::~DepthNeon() {
    {
        const std::lock_guard<std::mutex> lock(mutex_);
        stop_ = true;
    }
    start_.notify_all();
    for (std::thread& thread : pool_) {
        thread.join();
    }
}

void DepthNeon::computeDepth(const std::uint8_t* packet, float min, float max, float* depth,
                             float* infrared) {
    packet_ = packet;
    min_ = min;
    max_ = max;
    depth_ = depth;
    infrared_ = infrared;
    run(Pass::Depth);
    run(Pass::Edges);
}

void DepthNeon::computeInfrared(const std::uint8_t* packet, float* infrared) {
    packet_ = packet;
    infrared_ = infrared;
    run(Pass::Infrared);
}

DepthNeon::Times DepthNeon::takeTimes() {
    Times total;
    for (Worker& worker : workers_) {
        total.demodulate += worker.times.demodulate;
        total.smooth += worker.times.smooth;
        total.unwrap += worker.times.unwrap;
        total.edges += worker.times.edges;
        worker.times = Times();
    }
    return total;
}

void DepthNeon::run(Pass pass) {
    {
        const std::lock_guard<std::mutex> lock(mutex_);
        pass_ = pass;
        running_ = count_ - 1;
        ++round_;
    }
    start_.notify_all();
    work(0);
    std::unique_lock<std::mutex> lock(mutex_);
    done_.wait(lock, [this] { return running_ == 0; });
}

void DepthNeon::loop(unsigned index) {
    std::uint64_t seen = 0;
    std::unique_lock<std::mutex> lock(mutex_);
    while (true) {
        start_.wait(lock, [&] { return stop_ || round_ != seen; });
        if (stop_) {
            return;
        }
        seen = round_;
        lock.unlock();
        work(index);
        lock.lock();
        if (--running_ == 0) {
            done_.notify_one();
        }
    }
}

void DepthNeon::work(unsigned index) {
    const std::size_t first = kHeight * index / count_;
    const std::size_t last = kHeight * (index + 1) / count_;
    switch (pass_) {
        case Pass::Depth: depthRows(workers_[index], first, last); break;
        case Pass::Edges: edgeRows(workers_[index], first, last); break;
        case Pass::Infrared: infraredRows(workers_[index], first, last); break;
    }
}

void DepthNeon::depthRows(Worker& worker, std::size_t first, std::size_t last) {
    Clock::time_point clock = Clock::now();
    const auto prepare = [&](std::size_t y) {
        Row* rows = &worker.rows[y % 3 * kFrequencies];
        for (std::size_t f = 0; f < kFrequencies; ++f) {
            const std::uint8_t* image = packet_ + 3 * f * kImageBytes + packetRow(y) * kRowBytes;
            const std::uint8_t* const images[3] = {image, image + kImageBytes,
                                                   image + 2 * kImageBytes};
            demodulate(images, rotation_.data() + (y * kFrequencies + f) * kWidth * 4, rows[f]);
        }
        if (infrared_ && y >= first && y < last) {
            infraredRow(rows, infrared_ + y * kWidth);
        }
        worker.times.demodulate += lap(clock);
        for (std::size_t f = 0; f < kFrequencies; ++f) {
            sumAcross(rows[f]);
        }
        worker.times.smooth += lap(clock);
    };

    if (first > 0) {
        prepare(first - 1);
    }
    prepare(first);
    for (std::size_t y = first; y < last; ++y) {
        if (y + 1 < kHeight) {
            prepare(y + 1);
        }
        float* depth = rawDepth_.data() + y * kWidth;
        float* amplitude = amplitude_.data() + y * kWidth;
        // The first and the last row lack neighbours.
        if (y == 0 || y + 1 == kHeight) {
            std::memset(depth, 0, kWidth * sizeof(float));
            std::memset(amplitude, 0, kWidth * sizeof(float));
            continue;
        }
        const Row* rows[3][kFrequencies];
        for (std::size_t i = 0; i < 3; ++i) {
            for (std::size_t f = 0; f < kFrequencies; ++f) {
                rows[i][f] = &worker.rows[(y + i - 1) % 3 * kFrequencies + f];
            }
        }
        unwrapRow(rows, scale_.data() + y * kWidth, offset_.data() + y * kWidth, depth, amplitude);
        depth[0] = depth[kWidth - 1] = 0;
        worker.times.unwrap += lap(clock);
    }
}

void DepthNeon::edgeRows(Worker& worker, std::size_t first, std::size_t last) {
    Clock::time_point clock = Clock::now();
    for (std::size_t y = first; y < last; ++y) {
        if (y == 0 || y + 1 == kHeight) {
            std::memset(depth_ + y * kWidth, 0, kWidth * sizeof(float));
            continue;
        }
        edgeRow(rawDepth_.data() + y * kWidth, amplitude_.data() + y * kWidth, min_, max_,
                worker.columns[0], depth_ + y * kWidth);
    }
    worker.times.edges += lap(clock);
}

void DepthNeon::infraredRows(Worker& worker, std::size_t first, std::size_t last) {
    Clock::time_point clock = Clock::now();
    Row* rows = worker.rows.data();
    for (std::size_t y = first; y < last; ++y) {
        for (std::size_t f = 0; f < kFrequencies; ++f) {
            const std::uint8_t* image = packet_ + 3 * f * kImageBytes + packetRow(y) * kRowBytes;
            const std::uint8_t* const images[3] = {image, image + kImageBytes,
                                                   image + 2 * kImageBytes};
            demodulate(images, rotation_.data() + (y * kFrequencies + f) * kWidth * 4, rows[f]);
        }
        infraredRow(rows, infrared_ + y * kWidth);
    }
    worker.times.demodulate += lap(clock);
}

}  // namespace kinect
