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

[![Arduino UNO Q with the server running and the Kinect connected](docs/media/uno-q.gif)](docs/media/uno-q.mp4)

On an Arduino UNO Q the LED matrix shows the state of the camera:

| Ready | Kinect not connected |
|---|---|
| ![Moving fringes, then 3D](docs/media/led-ready.gif) | ![Pulsing KO](docs/media/led-missing.gif) |

It is developed on Windows x64; the final host is an Arduino UNO Q (Debian, ARM64).

## Where the images are computed

With the server on an Arduino UNO Q the work is shared between the board and the PC:

| Image | Size | Sent by the board | Computed by |
|---|---|---|---|
| `Range`, `Infrared` | 512x424, that of the sensor | the finished image | the board, with NEON |
| `Intensity` | 1920x1080, that of the sensor | the JPEG of the sensor, untouched | the PC: the producer decodes it inside the application |

Full HD is only possible in this way, for two reasons:

- **Network**: at 30 Hz the decoded images would need about 1500 Mbit/s, more than
  Gigabit Ethernet. As JPEG they need about 200.
- **Processor**: the board needs 38 ms to decode an image even at half the size, and a
  new one can arrive every 33 ms.

For the depth it is the opposite: the raw data of the sensor need about 650 Mbit/s, the
finished image about 100, and the board is fast enough to compute it.

A server on Windows sends `Intensity` at 960x540, not compressed.

## Getting started

From nothing to the images of the Kinect on a Windows PC, with the server on an
Arduino UNO Q. You need:

- a Kinect v2 with its adapter for Windows (power supply and USB 3);
- an Arduino UNO Q with its system already set up and connected to your network, and
  a powered USB-C hub with a USB 3 port for the Kinect;
- for the [full speed](#cable-or-wi-fi), a Gigabit Ethernet adapter on the hub;
- a 64-bit Windows PC with [Git](https://git-scm.com),
  [CMake](https://cmake.org/download/) 3.20+ and Visual Studio 2022 with the C++
  tools.

### 1. Prepare the board

In a terminal of the board, also through SSH, install the tools and build
libfreenect2:

```
sudo apt update
sudo apt install build-essential cmake git pkg-config libusb-1.0-0-dev libturbojpeg0-dev
cd ~
git clone --branch v0.2.1 --depth 1 https://github.com/OpenKinect/libfreenect2.git
cd libfreenect2
cmake -B build -DCMAKE_BUILD_TYPE=Release -DBUILD_EXAMPLES=OFF -DENABLE_CXX11=ON -DENABLE_OPENCL=OFF -DENABLE_OPENGL=OFF -DCMAKE_INSTALL_PREFIX=$HOME/freenect2
cmake --build build -j3 --target install
sudo cp platform/linux/udev/90-kinect2.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules
```

Then connect the Kinect to the hub, or unplug it and plug it in again.

### 2. Build and start the server

Still on the board:

```
cd ~
git clone https://github.com/SimoSbara/kinect-gentl.git
cd kinect-gentl
cmake -B build -DCMAKE_PREFIX_PATH=$HOME/freenect2
cmake --build build -j3
hostname -I
./build/kinect_server 0.0.0.0
```

`hostname -I` prints the address of the board, needed below. The server is ready when
it prints `Kinect ... connected` and `listening on 0.0.0.0 port 48210`. Anyone on the
network can use the camera: do this only on a network that you trust. `Ctrl+C` stops
the server.

If you want, load the [sketch of the LED matrix](#led-matrix-of-the-arduino-uno-q) and
make the server [start with the board](#starting-with-the-board).

### 3. Build the producer on the PC

In PowerShell, in the folder where you want the sources:

```powershell
git clone https://github.com/microsoft/vcpkg.git
.\vcpkg\bootstrap-vcpkg.bat
git clone https://github.com/SimoSbara/network-gentl-producer.git
cd network-gentl-producer
cmake -P cmake/FetchGenTLHeader.cmake
cmake -S . -B build -G "Visual Studio 17 2022" -A x64 -DCMAKE_TOOLCHAIN_FILE="$PWD/../vcpkg/scripts/buildsystems/vcpkg.cmake"
cmake --build build --config Release
```

The result is `build\Release\network_gentl_producer.cti`.

### 4. See the images

With the server running, start a GenICam application from the same window, for
example [Balluff ImpactControlCenter](https://github.com/SimoSbara/network-gentl-producer#example-balluff-impactcontrolcenter).
Replace the address with that of the board:

```powershell
$env:GENICAM_GENTL64_PATH = "$PWD\build\Release"
$env:RGBD_GENTL_DEVICES = "192.168.1.50"
& "C:\Program Files\Balluff\ImpactAcquire\bin\x64\ImpactControlCenter.exe"
```

Open the camera `KINECT-V2-...` and start the acquisition. While it is stopped,
`ComponentSelector` chooses the image: `Range` (depth in millimetres), `Infrared` or
`Intensity` (colour). `Range` looks almost black on a 16-bit scale: reduce the range
of the display.

### If something does not work

| Problem | What to check |
|---|---|
| The server never prints `connected` | The power supply of the Kinect, the USB 3 port, the udev rule; then plug the Kinect in again |
| No camera in the application | `Test-NetConnection 192.168.1.50 -Port 48210` must succeed; the variables must be set before the application starts, in the same window |
| Still no camera | Build the server and the producer from the current versions: their protocol versions must match |
| Few images per second | The network: use a [cable](#cable-or-wi-fi). At 30 Hz `Range` needs about 100 Mbit/s and `Intensity` about 200. For `Intensity`, also more light |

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

The commands are in [Getting started](#1-prepare-the-board); `ctest --test-dir build`
runs the unit tests. OpenCL and OpenGL are not needed.

Here libfreenect2 only talks to the sensor (`KINECT_NEON`, on by default on ARM64), and
the images are computed [as described above](#where-the-images-are-computed).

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
again when it comes back. It can also be started before the Kinect is connected.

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

### Cable or Wi-Fi

Use a network cable for the full speed. Frame rates measured on an Arduino UNO Q, with
the Kinect and a Gigabit Ethernet adapter on the same USB-C hub:

| Image | Data of each image | Cable | Wi-Fi |
|---|---|---|---|
| `Range` | 0.43 MB | 30 fps | about 7 fps |
| `Infrared` | 0.43 MB | 30 fps | about 7 fps |
| `Intensity`, 1920x1080 | about 0.85 MB, JPEG | 15 fps, all that the sensor sent | about 7 fps |

The Kinect halves the frame rate of the colour when there is little light, as in this
test: at 30 fps `Intensity` needs about 200 Mbit/s, still to be tried. Over the cable no
frame was lost in 1200 of `Range` and 350 of `Intensity`, with nothing else running on
the board. The Wi-Fi depends on the distance and on the other devices.

The adapter was on a USB 2.0 port, 480 Mbit/s, which is enough: leave the USB 3 port to
the Kinect. With both connections the board has two addresses: `ip -br address` shows
them, and the application must use that of the cable.

### Starting with the board

On the Arduino UNO Q the server can start by itself when the board is powered, like a
real camera. Stop the one started by hand, then, in the folder of this repository:

```
sudo cp unoq/kinect-server.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now kinect-server
```

The service expects the program in `/home/arduino/kinect-gentl/build` and listens on
every network of the board: change the file if you need something else.

**When the [LED matrix](#led-matrix-of-the-arduino-uno-q) shows the moving fringes and
"3D", the camera is ready**: the Kinect was found and applications can connect. It takes
about half a minute from the power on. If it shows "KO", connect the Kinect or check its
power supply: the server keeps looking for it, there is nothing to restart.

| Command | Use |
|---|---|
| `systemctl status kinect-server` | is it running? |
| `journalctl -u kinect-server -f` | its messages |
| `sudo systemctl restart kinect-server` | after building a new version |
| `sudo systemctl stop kinect-server` | before starting it by hand |
| `sudo systemctl disable --now kinect-server` | no longer start with the board |

### LED matrix of the Arduino UNO Q

| LED matrix | Meaning |
|---|---|
| ![Moving fringes, then 3D](docs/media/led-ready.gif) | The Kinect is connected. The fringes are a sine shifted by 0, 120 and 240 degrees, as the light with which the sensor measures the distance |
| ![Pulsing KO](docs/media/led-missing.gif) | The server runs, but the Kinect is unplugged or has no power |
| Off, or something else | The server does not run, or the sketch is not loaded |

The matrix belongs to the microcontroller, which needs a sketch, loaded once from the
board itself. It replaces the sketch that is there:

```
arduino-cli compile --profile default --upload unoq/led_matrix
```

After an update of `unoq/led_matrix` load it again. The server works without it too.

The server and the sketch are on two different processors. Every 2 seconds, and at every
change, the server calls the function `camera_state` of the sketch, a remote procedure
call that goes through the `arduino-router` service of the board:

```
kinect_server --socket--> arduino-router --serial port--> camera_state(1) in the sketch
```

The sketch draws the animations by itself. If the calls stop for 7 seconds it turns the
matrix off, so that it never shows "3D" when the server is not there.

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

The computation of depth and infrared in `src/DepthNeon.cpp`, and the reference in
`tools/bench_processing.cpp`, are derived from
[libfreenect2](https://github.com/OpenKinect/libfreenect2), Copyright (c) 2014
individual OpenKinect contributors (`third_party/libfreenect2/CONTRIB`), under
Apache 2.0.

The libraries are not included: vcpkg downloads them. libfreenect2 is available
under Apache 2.0 or GPL 2.0, and is used here under Apache 2.0. libusb is
LGPL 2.1 or later and is linked dynamically. Whoever distributes the compiled
programs must also follow the licenses of these libraries.

This project is not affiliated with, sponsored or endorsed by Microsoft, Arduino or
Balluff. Kinect and Xbox are trademarks of Microsoft; the other names and trademarks
belong to their owners, and are used here only to say what the project works with.
