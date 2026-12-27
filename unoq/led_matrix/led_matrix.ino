// SPDX-License-Identifier: Apache-2.0
//
// Sketch for the microcontroller of an Arduino UNO Q: while kinect_server runs on
// the Linux side, the LED matrix shows the state of the camera. If the Kinect is
// connected it is the principle of the depth measurement, a sine shifted by 0, 120
// and 240 degrees, then "3D"; if not, a pulsing "KO". The server calls
// "camera_state" every 2 seconds; without calls the matrix turns off by itself.
#include <Arduino_LED_Matrix.h>
#include <Arduino_RouterBridge.h>

#include <math.h>

constexpr unsigned long kTimeout = 7000;  // milliseconds without calls
constexpr unsigned long kShiftTime = 900;  // for each of the three shifts
constexpr unsigned long kFadeTime = 350;
constexpr unsigned long kTextTime = 3500;  // fade included
constexpr unsigned long kPulseTime = 1600;
constexpr unsigned long kFrameTime = 40;
constexpr int kRows = 8;
constexpr int kColumns = 13;
constexpr int kLevels = 7;  // of brightness, besides off

enum State { kOff = 0, kReady = 1, kMissing = 2 };  // as in src/LedMatrix.cpp

const char* const kReadyText[kRows] = {
    ".####..####..",
    ".....#.#...#.",
    ".....#.#...#.",
    "..###..#...#.",
    ".....#.#...#.",
    ".....#.#...#.",
    ".####..####..",
    ".............",
};

const char* const kMissingText[kRows] = {
    ".#...#..###..",
    ".#..#..#...#.",
    ".#.#...#...#.",
    ".##....#...#.",
    ".#.#...#...#.",
    ".#..#..#...#.",
    ".#...#..###..",
    ".............",
};

Arduino_LED_Matrix matrix;
volatile unsigned long lastCall = 0;
volatile int wanted = kOff;
int shown = kOff;

// Runs in the thread of the bridge: the matrix is only used by loop().
bool setCameraState(int state) {
    if (state < kOff || state > kMissing) return false;
    lastCall = millis();
    wanted = state;
    return true;
}

// Vertical fringes, brightness from 0 to 1.
float fringeAt(int column, int shift) {
    constexpr float kPeriod = 6.5f;  // columns: two periods on the matrix
    constexpr float kTurn = 6.2831853f;
    const float sine = 0.5f + 0.5f * cosf(kTurn * (column / kPeriod - shift / 3.0f));
    return 0.55f * sine * (0.4f + 0.6f * sine);  // narrower peaks
}

// What to show `time` milliseconds after the Kinect was connected.
void drawReady(uint8_t* pixels, unsigned long time) {
    time %= 3 * kShiftTime + kTextTime;
    const int shift = time < 3 * kShiftTime ? static_cast<int>(time / kShiftTime) : 2;
    // The last fringes fade while the text appears.
    float text = 0;
    if (time > 3 * kShiftTime) text = fminf(static_cast<float>(time - 3 * kShiftTime) / kFadeTime, 1);
    for (int x = 0; x < kColumns; ++x) {
        const float fringe = fringeAt(x, shift) * (1 - text);
        for (int y = 0; y < kRows; ++y) {
            const float value = kReadyText[y][x] == '#' ? fmaxf(text, fringe) : fringe;
            pixels[y * kColumns + x] = static_cast<uint8_t>(value * kLevels + 0.5f);
        }
    }
}

// The same after it was unplugged.
void drawMissing(uint8_t* pixels, unsigned long time) {
    const float turn = 6.2831853f * static_cast<float>(time % kPulseTime) / kPulseTime;
    const float light = 0.6f + 0.4f * cosf(turn);
    for (int y = 0; y < kRows; ++y)
        for (int x = 0; x < kColumns; ++x)
            pixels[y * kColumns + x] =
                kMissingText[y][x] == '#' ? static_cast<uint8_t>(light * kLevels + 0.5f) : 0;
}

void setup() {
    matrix.begin();
    matrix.setGrayscaleBits(3);
    matrix.clear();
    Bridge.begin();
    Bridge.provide("camera_state", setCameraState);
}

void loop() {
    static unsigned long start = 0;
    if (wanted != kOff && millis() - lastCall > kTimeout) wanted = kOff;
    const int state = wanted;
    if (state != shown) start = millis();
    if (state != kOff) {
        uint8_t pixels[kRows * kColumns];
        if (state == kReady)
            drawReady(pixels, millis() - start);
        else
            drawMissing(pixels, millis() - start);
        matrix.draw(pixels);
    } else if (shown != kOff) {
        matrix.clear();
    }
    shown = state;
    delay(kFrameTime);
}
