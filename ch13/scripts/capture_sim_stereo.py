#!/usr/bin/env python3
"""Read-only ROS diagnostic: save the next stereo images and odometry pose."""
import argparse
import json
import struct
import time
import zlib
from pathlib import Path


def image_png(message):
    """Encode uncompressed ROS camera bytes without NumPy/OpenCV/cv_bridge."""
    layouts = {"mono8": (1, 0), "8UC1": (1, 0), "rgb8": (3, 2),
               "bgr8": (3, 2), "rgba8": (4, 6), "bgra8": (4, 6)}
    if message.encoding not in layouts:
        raise ValueError("Unsupported image encoding: " + message.encoding)
    channels, color_type = layouts[message.encoding]
    width, height, step = message.width, message.height, message.step
    data = bytes(message.data)
    row_size = width * channels
    if width <= 0 or height <= 0 or step < row_size or len(data) < height * step:
        raise ValueError("Invalid image dimensions, step or truncated data")
    rows = bytearray()
    for y in range(height):
        row = bytearray(data[y * step:y * step + row_size])
        if message.encoding in ("bgr8", "bgra8"):
            row[0::channels], row[2::channels] = row[2::channels], row[0::channels]
        rows.append(0)  # PNG filter: None. Ignore ROS row padding.
        rows.extend(row)

    def chunk(kind, payload):
        return (struct.pack(">I", len(payload)) + kind + payload +
                struct.pack(">I", zlib.crc32(kind + payload) & 0xffffffff))

    header = struct.pack(">IIBBBBB", width, height, 8, color_type, 0, 0, 0)
    return (b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", header) +
            chunk(b"IDAT", zlib.compress(rows)) + chunk(b"IEND", b""))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", default="/tmp/myslam-stereo-diagnostic")
    parser.add_argument("--check", action="store_true",
                        help="check ROS imports without connecting to DDS")
    args = parser.parse_args()
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image
    from std_msgs.msg import UInt8
    # Exercise generated ROS type support as well as Python-only imports.
    from rclpy.type_support import check_for_type_support
    for message_type in (Image, Odometry, UInt8):
        check_for_type_support(message_type)
    if args.check:
        print("ROS message imports OK; PNG capture needs no OpenCV/cv_bridge")
        return
    output = Path(args.output)
    output.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = rclpy.create_node("capture_sim_stereo")
    captured = {}

    def image_callback(message, side):
        if side in captured:
            return
        (output / (side + ".png")).write_bytes(image_png(message))
        captured[side] = {"sec": message.header.stamp.sec,
                          "nanosec": message.header.stamp.nanosec,
                          "frame": message.header.frame_id,
                          "encoding": message.encoding,
                          "width": message.width, "height": message.height}

    def odom_callback(message):
        pose = message.pose.pose
        captured["odom"] = {
            "position": [pose.position.x, pose.position.y, pose.position.z],
            "quaternion_xyzw": [pose.orientation.x, pose.orientation.y,
                                 pose.orientation.z, pose.orientation.w]}

    for side in ("left", "right"):
        node.create_subscription(Image, "/stereo/" + side + "/image_rect",
                                 lambda msg, s=side: image_callback(msg, s),
                                 qos_profile_sensor_data)
    node.create_subscription(Odometry, "/odom", odom_callback,
                             qos_profile_sensor_data)
    node.create_subscription(UInt8, "/visual_slam/status",
                             lambda msg: captured.update(status=msg.data), 10)
    deadline = time.monotonic() + 15
    try:
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
            if all(key in captured for key in ("left", "right", "odom", "status")):
                break
        (output / "metadata.json").write_text(json.dumps(captured, indent=2))
        print(json.dumps(captured, indent=2))
        if "left" not in captured or "right" not in captured:
            raise RuntimeError("No stereo images received within 15 seconds")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
