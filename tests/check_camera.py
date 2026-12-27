# SPDX-License-Identifier: Apache-2.0
"""Checks a running server through the GenTL producer, with Harvester.

    python tests/check_camera.py CTI ADDRESS CHECK

CHECK is Range, Infrared or Intensity (1000 frames, about 35 s each), or
restart, rates, depth, settings, nodes. A server has one client at a time: run one check at a time
on each camera.
"""
import argparse
import os
import sys
import time

import numpy as np

# Component: (pixel format, width, height, channels); the colour can also be 1920x1080
COMPONENTS = {
    "Range": ("Coord3D_C16", 512, 424, 1),
    "Infrared": ("Mono16", 512, 424, 1),
    "Intensity": ("RGB8", 960, 540, 3),
}
FIRST_FRAME_TIMEOUT = 10  # the sensor needs time to start


def fetch(ia, name, timeout=3):
    """Returns (frame id, timestamp in ns, copy of the image)."""
    with ia.fetch(timeout=timeout) as buffer:
        image = buffer.payload.components[0]
        pixel_format, width, height, channels = COMPONENTS[name]
        assert image.data_format == pixel_format, image.data_format
        if name == "Intensity" and image.width == 1920:
            width, height = 1920, 1080  # the server forwards the images of the sensor
        assert (image.width, image.height) == (width, height)
        shape = (height, width) if channels == 1 else (height, width, channels)
        return buffer.module.frame_id, buffer.timestamp_ns, image.data.reshape(shape).copy()


def acquire(ia, name, count):
    """Returns the ids, the timestamps, the last image and the start-up time."""
    begin = time.perf_counter()
    ia.start()
    frames = [fetch(ia, name, FIRST_FRAME_TIMEOUT)]
    startup = time.perf_counter() - begin
    for _ in range(count - 1):
        frame = fetch(ia, name)
        frames[-1] = frames[-1][:2] + (None,)
        frames.append(frame)
    ia.stop()
    ids = np.array([f[0] for f in frames], dtype=np.int64)
    stamps = np.array([f[1] for f in frames], dtype=np.int64)
    assert (np.diff(ids) > 0).all(), "the frame ids do not increase"
    assert (np.diff(stamps) > 0).all(), "the timestamps do not increase"
    return ids, stamps, frames[-1][2], startup


def fps(stamps):
    return (len(stamps) - 1) * 1e9 / (stamps[-1] - stamps[0])


def check_component(ia, name, count, save):
    ia.remote_device.node_map.ComponentSelector.value = name
    ids, stamps, image, startup = acquire(ia, name, count)
    lost = ids[-1] - ids[0] + 1 - len(ids)
    print(f"{name}: {len(ids)} frames, {fps(stamps):.2f} fps, {lost} lost, "
          f"first after {startup:.2f} s, longest pause {np.diff(stamps).max() / 1e6:.0f} ms, "
          f"values {image.min()}..{image.max()}, {np.mean(image != 0):.0%} not 0")
    if save:
        np.save(save, image)
    assert image.any(), "the image is empty"


def check_restart(ia):
    for i in range(12):
        name = list(COMPONENTS)[i % 3]
        ia.remote_device.node_map.ComponentSelector.value = name
        startup = acquire(ia, name, 5)[3]
        print(f"{name}: first frame after {startup:.2f} s")


def check_rates(ia):
    node_map = ia.remote_device.node_map
    for rate in (5, 10, 15, 20):
        node_map.AcquisitionFrameRate.value = rate
        ids, stamps, _, _ = acquire(ia, "Range", 5 * rate)
        lost = ids[-1] - ids[0] + 1 - len(ids)
        print(f"{rate} Hz: {fps(stamps):.2f} fps, {lost} lost")
        # Lost frames do not change the rate of the camera: count them too.
        real_rate = (ids[-1] - ids[0]) * 1e9 / (stamps[-1] - stamps[0])
        assert abs(real_rate - rate) < 0.05 * rate, f"{real_rate:.2f} Hz"


def check_depth(ia):
    node_map = ia.remote_device.node_map
    node_map.DepthRangeMin.value = 1000
    node_map.DepthRangeMax.value = 2000
    image = acquire(ia, "Range", 10)[2]
    valid = image[image != 0]
    print(f"{valid.size} pixels between 1000 and 2000 mm")
    assert ((valid >= 1000) & (valid <= 2000)).all()
    node_map.DepthRangeMin.value = 0
    node_map.DepthRangeMax.value = 8000
    # Median over time and over the 10x10 pixels in the middle, for a tape measure.
    ia.start()
    images = [fetch(ia, "Range", FIRST_FRAME_TIMEOUT)[2] for _ in range(30)]
    ia.stop()
    middle = np.stack(images)[:, 207:217, 251:261]
    middle = middle[middle != 0]
    if middle.size:
        print(f"middle: {np.median(middle):.0f} mm, deviation {middle.std():.1f} mm")
    else:
        print("middle: no valid depth")


def set_defaults(ia):
    """The server keeps the settings of the previous client."""
    node_map = ia.remote_device.node_map
    node_map.ComponentSelector.value = "Range"
    node_map.AcquisitionFrameRate.value = 30
    node_map.DepthRangeMax.value = 8000  # first: the minimum cannot be above it
    node_map.DepthRangeMin.value = 500


def check_settings(h):
    names = ("ComponentSelector", "AcquisitionFrameRate", "DepthRangeMin", "DepthRangeMax")
    values = ("Infrared", 7, 700, 3000)
    ia = h.create(0)
    set_defaults(ia)
    for name, value in zip(names, values):
        getattr(ia.remote_device.node_map, name).value = value
    ia.destroy()
    ia = h.create(0)
    kept = tuple(getattr(ia.remote_device.node_map, name).value for name in names)
    print("after closing and opening:", dict(zip(names, kept)))
    set_defaults(ia)
    ia.destroy()
    assert kept == values, "the settings were not kept"


def check_nodes(ia):
    """Every feature of the XML must have its registers in the server."""
    from genicam.genapi import EAccessMode
    url = ia.remote_device.port.url_info_list[0]
    print("XML", url.file_name, url.file_size, "bytes")
    assert url.file_name.startswith("camera_"), "the server does not send its XML"
    read = 0
    for name in COMPONENTS:
        ia.remote_device.node_map.ComponentSelector.value = name
        for node in ia.remote_device.node_map.nodes:
            if (node.node.get_access_mode() in (EAccessMode.RO, EAccessMode.RW)
                    and hasattr(node, "to_string")):
                node.to_string()
                read += 1
    print(read, "values read")
    assert read > 100


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("cti")
    parser.add_argument("address")
    parser.add_argument("check", choices=[*COMPONENTS, "restart", "rates", "depth", "settings", "nodes"])
    parser.add_argument("--frames", type=int, default=1000)
    parser.add_argument("--save", help="write the last image to this .npy file")
    args = parser.parse_args()

    os.environ["RGBD_GENTL_DEVICES"] = args.address  # read when the .cti is loaded
    from harvesters.core import Harvester
    h = Harvester()
    try:
        h.add_file(os.path.abspath(args.cti), check_existence=True, check_validity=True)
        h.update()
        if not h.device_info_list:
            sys.exit(f"no camera at {args.address}")
        print("camera", h.device_info_list[0].id_)
        if args.check == "settings":
            check_settings(h)
        else:
            ia = h.create(0)
            set_defaults(ia)
            if args.check in COMPONENTS:
                check_component(ia, args.check, args.frames, args.save)
            else:
                {"restart": check_restart, "rates": check_rates, "depth": check_depth,
                 "nodes": check_nodes}[args.check](ia)
            set_defaults(ia)
            ia.destroy()
    finally:
        h.reset()
    print("ok")


if __name__ == "__main__":
    main()
