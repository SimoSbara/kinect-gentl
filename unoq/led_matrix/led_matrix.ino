// SPDX-License-Identifier: Apache-2.0
//
// Sketch for the microcontroller of an Arduino UNO Q: shows "3D" on the LED
// matrix while kinect_server runs on the Linux side. The server calls "show_3d"
// every 2 seconds; without calls the matrix turns off by itself.
#include <Arduino_LED_Matrix.h>
#include <Arduino_RouterBridge.h>

constexpr unsigned long kTimeout = 7000;  // milliseconds without calls
constexpr int kRows = 8;
constexpr int kColumns = 13;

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

void draw(bool on) {
    uint8_t pixels[kRows * kColumns];
    for (int y = 0; y < kRows; ++y)
        for (int x = 0; x < kColumns; ++x)
            pixels[y * kColumns + x] = on && kText[y][x] == '#' ? 7 : 0;
    matrix.draw(pixels);
}

void setup() {
    matrix.begin();
    matrix.setGrayscaleBits(3);
    draw(false);
    Bridge.begin();
    Bridge.provide("show_3d", show3d);
}

void loop() {
    if (wanted && millis() - lastCall > kTimeout) wanted = false;
    if (wanted != shown) {
        shown = wanted;
        draw(shown);
    }
    delay(20);
}
