// SPDX-License-Identifier: Apache-2.0
//
// Sketch for the microcontroller of an Arduino UNO Q: while kinect_server
// runs on the Linux side, the LED matrix shows the principle of the depth
// measurement: a sine shifted by 0, 120 and 240 degrees, then "3D". The server
// calls "show_3d" every 2 seconds; without calls the matrix turns off by itself.
#include <Arduino_LED_Matrix.h>
#include <Arduino_RouterBridge.h>

#include <math.h>

constexpr unsigned long kTimeout = 7000;  // milliseconds without calls
constexpr unsigned long kShiftTime = 900;  // for each of the three shifts
constexpr unsigned long kFadeTime = 350;
constexpr unsigned long kTextTime = 3500;  // fade included
constexpr unsigned long kFrameTime = 40;
constexpr int kRows = 8;
constexpr int kColumns = 13;
constexpr int kLevels = 7;  // of brightness, besides off

const char* const kText[kRows] = {
    ".####..####..",
    ".....#.#...#.",
    ".....#.#...#.",
    "..###..#...#.",
    ".....#.#...#.",
    ".....#.#...#.",
    ".####..####..",
    ".............",
};

Arduino_LED_Matrix matrix;
volatile unsigned long lastCall = 0;
volatile bool wanted = false;
bool shown = false;

// Runs in the thread of the bridge: the matrix is only used by loop().
bool show3d(bool on) {
    lastCall = millis();
    wanted = on;
    return true;
}

// Vertical fringes, brightness from 0 to 1.
float fringeAt(int column, int shift) {
    constexpr float kPeriod = 6.5f;  // columns: two periods on the matrix
    constexpr float kTurn = 6.2831853f;
    const float sine = 0.5f + 0.5f * cosf(kTurn * (column / kPeriod - shift / 3.0f));
    return 0.55f * sine * (0.4f + 0.6f * sine);  // narrower peaks
}

// What to show `time` milliseconds after the start.
void drawFrame(uint8_t* pixels, unsigned long time) {
    time %= 3 * kShiftTime + kTextTime;
    const int shift = time < 3 * kShiftTime ? static_cast<int>(time / kShiftTime) : 2;
    // The last fringes fade while the text appears.
    float text = 0;
    if (time > 3 * kShiftTime) text = fminf(static_cast<float>(time - 3 * kShiftTime) / kFadeTime, 1);
    for (int x = 0; x < kColumns; ++x) {
        const float fringe = fringeAt(x, shift) * (1 - text);
        for (int y = 0; y < kRows; ++y) {
            const float value = kText[y][x] == '#' ? fmaxf(text, fringe) : fringe;
            pixels[y * kColumns + x] = static_cast<uint8_t>(value * kLevels + 0.5f);
        }
    }
}

void setup() {
    matrix.begin();
    matrix.setGrayscaleBits(3);
    matrix.clear();
    Bridge.begin();
    Bridge.provide("show_3d", show3d);
}

void loop() {
    static unsigned long start = 0;
    if (wanted && millis() - lastCall > kTimeout) wanted = false;
    if (wanted && !shown) start = millis();
    if (wanted) {
        uint8_t pixels[kRows * kColumns];
        drawFrame(pixels, millis() - start);
        matrix.draw(pixels);
    } else if (shown) {
        matrix.clear();
    }
    shown = wanted;
    delay(kFrameTime);
}
