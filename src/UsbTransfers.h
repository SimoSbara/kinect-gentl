// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <cstdlib>

namespace kinect {

// Makes libfreenect2 ask for the depth packets in few large blocks. With its
// default for Linux, 60 blocks of 8 packets, the USB controller of the Arduino
// UNO Q cannot always reach the memory in time ("HC couldn't access mem fast
// enough" in the kernel log) and 6-19% of the frames are damaged.
//
// 7 blocks of 64 packets hold 56 ms of data and stay below the 16 MB that Linux
// grants to USB programs by default. Variables already set are not changed. To
// be called before starting any thread.
inline void useLargeUsbTransfers() {
#ifdef __linux__
    setenv("LIBFREENECT2_IR_PACKETS", "64", 0);
    setenv("LIBFREENECT2_IR_TRANSFERS", "7", 0);
#endif
}

}  // namespace kinect
