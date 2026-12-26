# kinect-gentl

Server that reads an Xbox Kinect v2 with
[libfreenect2](https://github.com/OpenKinect/libfreenect2) and publishes it over
TCP for the GenTL producer
[rgbd-gentl-producer](https://github.com/SimoSbara/rgbd-gentl-producer), so that
GenICam applications such as Harvester and ImpactControlCenter can use it.

```
Kinect v2 --USB 3--> kinect_server --TCP--> rgbd_gentl_producer.cti --> application
```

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

## Running

```
kinect_server [--cpu] [address] [port]
```

It listens on 127.0.0.1 port 48210 unless told otherwise. The protocol has no
access control: use other addresses only on a trusted network. On the client, set
`RGBD_GENTL_DEVICES` to the address of the server before starting the application.

A Kinect that is unplugged ends the acquisition with an error; the server opens it
again when it comes back.

Like a real camera, the server keeps the settings (component, frame rate, depth
range) when an application closes the camera. Restarting the server resets them.

Depth and infrared are computed with OpenCL, or on the processor with `--cpu`,
which is much slower. `LIBFREENECT2_LOGGER_LEVEL=debug` shows the messages of
libfreenect2.

## Testing with a camera

With the server running, in an environment with `harvesters` and `numpy`:

```
python tests/check_camera.py <path to rgbd_gentl_producer.cti> 127.0.0.1 Range
```

The other checks are `Infrared`, `Intensity`, `restart`, `rates`,
`depth` and `settings`.

## Licensing

The code in this repository is licensed under Apache 2.0, except the recipe in
`vcpkg-ports`, which comes from [vcpkg](https://github.com/microsoft/vcpkg) and
keeps its MIT license (`vcpkg-ports/LICENSE.txt`).

The libraries are not included: vcpkg downloads them. libfreenect2 is available
under Apache 2.0 or GPL 2.0, and is used here under Apache 2.0. libusb is
LGPL 2.1 or later and is linked dynamically. Whoever distributes the compiled
programs must also follow the licenses of these libraries.

This project is not affiliated with Microsoft. Kinect and Xbox are its trademarks.
