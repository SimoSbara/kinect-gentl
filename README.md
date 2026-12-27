# kinect-gentl

Server that reads an Xbox Kinect v2 with
[libfreenect2](https://github.com/OpenKinect/libfreenect2) and publishes it over
TCP for the GenTL producer
[network-gentl-producer](https://github.com/SimoSbara/network-gentl-producer), so that
GenICam applications such as Harvester and ImpactControlCenter can use it.

```
Kinect v2 --USB 3--> kinect_server --TCP--> network_gentl_producer.cti --> application
```

The server also sends `xml/kinect.xml`, the GenICam description of the camera: the
producer passes it to the application without knowing what the Kinect can do. A new
feature needs a node there and a register in `src/KinectBackend.cpp`.

It is developed on Windows x64; the final host is an Arduino UNO Q (Debian, ARM64).

## Building on Windows

You need Visual Studio 2022, CMake 3.20+ and [vcpkg](https://github.com/microsoft/vcpkg),
which builds libfreenect2 with OpenCL during the first configuration.

```
cmake -S . -B build -G "Visual Studio 17 2022" -A x64 -DCMAKE_TOOLCHAIN_FILE=<vcpkg>/scripts/buildsystems/vcpkg.cmake
cmake --build build --config Release
ctest --test-dir build -C Release
```

The protocol and the server code are downloaded from the repository of the
producer. To use a local copy, add
`-DFETCHCONTENT_SOURCE_DIR_RGBD_PRODUCER=<path>`.

The Kinect needs a USB 3 port and the
[UsbDk](https://github.com/daynix/UsbDk/releases) driver. Do not install libusbK too.

## Building on Debian ARM64

The system needs `build-essential cmake git pkg-config libusb-1.0-0-dev
libturbojpeg0-dev` and libfreenect2 0.2.1, without OpenCL or OpenGL:

```
git clone --branch v0.2.1 --depth 1 https://github.com/OpenKinect/libfreenect2.git
cd libfreenect2
cmake -B build -DCMAKE_BUILD_TYPE=Release -DBUILD_EXAMPLES=OFF -DENABLE_CXX11=ON -DENABLE_OPENCL=OFF -DENABLE_OPENGL=OFF -DCMAKE_INSTALL_PREFIX=$HOME/freenect2
cmake --build build -j3 --target install
sudo cp platform/linux/udev/90-kinect2.rules /etc/udev/rules.d/
```

Then, in this repository:

```
cmake -B build -DCMAKE_PREFIX_PATH=$HOME/freenect2
cmake --build build -j3
ctest --test-dir build
```

Here libfreenect2 only talks to the sensor (`KINECT_NEON`, on by default on ARM64).
Depth and infrared are computed by this server. The colour images are sent as the
sensor makes them, JPEG of 1920x1080 pixels, and decoded by the producer. On Windows
they are 960x540 and not compressed.

## Running

```
kinect_server [--cpu | --threads N] [address] [port]
```

It listens on 127.0.0.1 port 48210 unless told otherwise. The protocol has no
access control: use other addresses only on a trusted network. On the client, set
`RGBD_GENTL_DEVICES` to the address of the server before starting the application. The
producer has an
[example with Balluff ImpactControlCenter](https://github.com/SimoSbara/network-gentl-producer#example-balluff-impactcontrolcenter).

A Kinect that is unplugged ends the acquisition with an error; the server opens it
again when it comes back.

Like a real camera, the server keeps the settings (component, frame rate, depth
range) when an application closes the camera. Restarting the server resets them.

On Windows depth and infrared are computed with OpenCL, or on the processor with
`--cpu`, which is much slower. On ARM64 they are computed with NEON on 2 threads;
`--threads` changes their number. Times per depth frame on an Arduino UNO Q:

| Threads | Depth | Infrared |
|---|---|---|
| 1 | 42.7 ms | 16.7 ms |
| 2 | 22.1 ms | 8.5 ms |
| 3 | 15.0 ms | 5.8 ms |
| 4 | 11.7 ms | 4.5 ms |

The NEON version uses a 3x3 mean instead of the bilateral filter of libfreenect2.
On a recorded scene between 0.45 and 1.07 m the results differ by 0.1 mm (median),
with the same noise. `record_raw` saves frames and `bench_processing` repeats these
measurements on them.

`LIBFREENECT2_LOGGER_LEVEL=debug` shows the messages of libfreenect2 and, every 150
frames, the frame rate, the conversion time and the missing frames.

### LED matrix of the Arduino UNO Q

While the server runs, the LED matrix of the board shows a sine shifted by 0, 120
and 240 degrees, as the light of the sensor, and then "3D". The matrix belongs
to the microcontroller, which needs a sketch, loaded once from the board itself.
It replaces the sketch that is there:

```
arduino-cli compile --profile default --upload unoq/led_matrix
```

The server works without it too.

## Testing with a camera

With the server running, in an environment with `harvesters` and `numpy`:

```
python tests/check_camera.py <path to network_gentl_producer.cti> 127.0.0.1 Range
```

The other checks are `Infrared`, `Intensity`, `restart`, `rates`,
`depth`, `settings` and `nodes`.

## Licensing

The code in this repository is licensed under Apache 2.0, except the recipe in
`vcpkg-ports`, which comes from [vcpkg](https://github.com/microsoft/vcpkg) and
keeps its MIT license (`vcpkg-ports/LICENSE.txt`).

The libraries are not included: vcpkg downloads them. libfreenect2 is available
under Apache 2.0 or GPL 2.0, and is used here under Apache 2.0. libusb is
LGPL 2.1 or later and is linked dynamically. Whoever distributes the compiled
programs must also follow the licenses of these libraries.

This project is not affiliated with Microsoft. Kinect and Xbox are its trademarks.
