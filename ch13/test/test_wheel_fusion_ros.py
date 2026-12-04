#!/usr/bin/env python3
"""Exercise the installed SLAM node with wheel TF and synthetic stereo images.

Run with Humble/workspace sourced in an unused ROS_DOMAIN_ID. No Gazebo,
vocabulary, GUI, NumPy, or Python OpenCV dependency is required.
"""
import argparse
import csv
import math
import os
from pathlib import Path
import random
import signal
import statistics
import struct
import subprocess
import tempfile
import time

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Path as RosPath
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Image, PointCloud2
from nav_msgs.msg import Odometry
from std_msgs.msg import UInt8
from tf2_ros import Buffer, StaticTransformBroadcaster, TransformListener


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--initial-map-yaw", type=float, default=0.)
    args = parser.parse_args()
    yaw = args.initial_map_yaw
    cosine, sine = math.cos(yaw), math.sin(yaw)
    expected_x, expected_y = .19 * cosine - .05 * sine, .19 * sine + .05 * cosine
    c, s = math.cos(yaw / 2), math.sin(yaw / 2)
    expected_quaternion = (-.5 * (c + s), .5 * (c - s), .5 * (s - c), .5 * (c + s))
    rclpy.init()
    node = rclpy.create_node("test_wheel_fusion")
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    publishers = [node.create_publisher(Image, f"/stereo/{side}/image_rect",
                                       qos_profile_sensor_data)
                  for side in ("left", "right")]
    paths, statuses, odometry, clouds = [], [], [], []
    durable = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    path_sub = node.create_subscription(RosPath, "/visual_slam/path", paths.append, durable)
    status_sub = node.create_subscription(UInt8, "/visual_slam/status", statuses.append, 10)
    odom_sub = node.create_subscription(Odometry, "/visual_slam/odometry", odometry.append, qos_profile_sensor_data)
    cloud_sub = node.create_subscription(PointCloud2, "/visual_slam/map_points", clouds.append, durable)
    width, height, disparity = 320, 240, 6
    rng = random.Random(7)
    noise = bytes(rng.randrange(256) for _ in range(width * height))
    # A small blur makes LK's interpolation and gradient assumptions realistic.
    pixels = bytearray(noise)
    for y in range(1, height - 1):
        for x in range(1, width - 1):
            i = y * width + x
            pixels[i] = (4 * noise[i] + 2 * (noise[i - 1] + noise[i + 1] +
                         noise[i - width] + noise[i + width]) + noise[i - width - 1] +
                         noise[i - width + 1] + noise[i + width - 1] +
                         noise[i + width + 1]) // 16
    right = b"".join(pixels[y * width + disparity:(y + 1) * width] + bytes(disparity)
                     for y in range(height))
    images = []
    for side, data in zip(("left", "right"), (pixels, right)):
        msg = Image()
        msg.header.frame_id = f"stereo_{side}_optical_frame"
        msg.width, msg.height, msg.step = width, height, width
        msg.encoding = "mono8"
        msg.data = bytes(data)
        images.append(msg)

    def pump(seconds):
        deadline = time.monotonic() + seconds
        next_image = 0.
        while time.monotonic() < deadline:
            if time.monotonic() >= next_image:
                stamp = node.get_clock().now().to_msg()
                for pub, msg in zip(publishers, images):
                    msg.header.stamp = stamp
                    pub.publish(msg)
                next_image = time.monotonic() + .12
            rclpy.spin_once(node, timeout_sec=.02)

    root = Path(__file__).resolve().parents[1]
    binary = root / "ros2_install/myslam/lib/myslam/stereo_slam_node"
    with tempfile.TemporaryDirectory(prefix="myslam-wheel-ros-") as directory:
        with tempfile.TemporaryFile(mode="w+") as log:
            params = {"use_wheel_odometry": "true", "wheel_planar_motion": "true",
                      "enable_loop_closing": "false", "enable_relocalization": "false",
                      "save_on_shutdown": "false", "fx": "200.0", "fy": "200.0",
                      "cx": "159.5", "cy": "119.5", "baseline": "0.1",
                      "initial_map_yaw": str(yaw),
                      "output_dir": directory}
            command = [str(binary), "--ros-args"]
            for key, value in params.items():
                command += ["-p", f"{key}:={value}"]
            proc = subprocess.Popen(command, env=dict(os.environ, ROS_LOG_DIR=directory),
                                    stdout=log, stderr=subprocess.STDOUT)
            try:
                # Wait for an observable callback result rather than assuming
                # DDS discovery completes within a fixed three seconds.
                deadline = time.monotonic() + 12
                csv_path = Path(directory) / "wheel_consistency.csv"
                while not csv_path.exists() and time.monotonic() < deadline:
                    pump(.5)
                assert proc.poll() is None, "SLAM node exited"
                assert csv_path.exists(), "SLAM node did not receive stereo images"
                pump(1)
                assert not any(path.poses for path in paths), "wheel fusion accepted images without TF"
                log.seek(0)
                assert "Wheel fusion waiting for exact image-time odometry" in log.read(), "missing TF was not rejected"
                broadcaster = StaticTransformBroadcaster(node)
                transform = TransformStamped()
                transform.header.stamp = node.get_clock().now().to_msg()
                base = TransformStamped()
                base.header.stamp = transform.header.stamp
                base.header.frame_id = "odom"
                base.child_frame_id = "base_footprint"
                base.transform.rotation.w = 1.
                transform.header.frame_id = "base_footprint"
                transform.child_frame_id = "stereo_left_optical_frame"
                transform.transform.translation.x = .19
                transform.transform.translation.y = .05
                transform.transform.translation.z = .21
                rotation = transform.transform.rotation
                rotation.x, rotation.y, rotation.z, rotation.w = -.5, .5, -.5, .5
                broadcaster.sendTransform([base, transform])
                deadline = time.monotonic() + 12
                while (not paths or len(paths[-1].poses) < 20 or not odometry or not clouds) and time.monotonic() < deadline:
                    pump(.5)
                assert any(status.data == 1 for status in statuses), "tracking did not become GOOD"
                assert paths and len(paths[-1].poses) >= 10, "no trajectory with wheel TF"
                for pose in paths[-1].poses:
                    assert abs(pose.pose.position.x - expected_x) < .01, "initial heading did not rotate camera X"
                    assert abs(pose.pose.position.y - expected_y) < .01, "initial heading did not rotate camera Y"
                    assert abs(pose.pose.position.z - .21) < .01, "camera height drifted"
                    orientation = pose.pose.orientation
                    dot = sum(a * b for a, b in zip(expected_quaternion,
                              (orientation.x, orientation.y, orientation.z, orientation.w)))
                    assert abs(abs(dot) - 1.) < .001, "optical orientation was not preserved"
                assert odometry and abs(odometry[-1].pose.pose.position.x - expected_x) < .01
                assert abs(odometry[-1].pose.pose.position.y - expected_y) < .01
                body = buffer.lookup_transform("map", "base_footprint", Time()).transform
                body_yaw = math.atan2(2 * (body.rotation.w * body.rotation.z + body.rotation.x * body.rotation.y),
                                      1 - 2 * (body.rotation.y**2 + body.rotation.z**2))
                assert abs(math.atan2(math.sin(body_yaw - yaw), math.cos(body_yaw - yaw))) < .01, "robot TF heading disagrees with spawn"
                assert math.hypot(body.translation.x, body.translation.y) < .01, "rotation shifted the robot origin"
                cloud = clouds[-1]
                offsets = {field.name: field.offset for field in cloud.fields}
                errors = []
                fmt = ">f" if cloud.is_bigendian else "<f"
                for index in range(cloud.width):
                    x = struct.unpack_from(fmt, cloud.data, index * cloud.point_step + offsets["x"])[0]
                    y = struct.unpack_from(fmt, cloud.data, index * cloud.point_step + offsets["y"])[0]
                    errors.append(abs(cosine * x + sine * y - (.19 + 200 * .1 / disparity)))
                assert len(errors) >= 10 and statistics.median(errors) < .05, "sparse map was not rotated with robot and path"
                print("PASS: missing image-time TF prevents tracking; wheel TF enables GOOD tracking")
                print(f"PASS: initial yaw {yaw} applied consistently to camera path, odometry, robot TF and sparse map")
            except Exception:
                log.seek(0)
                print(log.read())
                raise
            finally:
                if proc.poll() is None:
                    proc.send_signal(signal.SIGINT)
                    try:
                        proc.wait(timeout=8)
                    except subprocess.TimeoutExpired:
                        proc.kill()
                        proc.wait()
                node.destroy_subscription(path_sub)
                node.destroy_subscription(status_sub)
                node.destroy_subscription(odom_sub)
                node.destroy_subscription(cloud_sub)
                node.destroy_node()
                rclpy.shutdown()
            with (Path(directory) / "wheel_consistency.csv").open() as stream:
                rows = list(csv.DictReader(stream))
            assert len(rows) >= 10, "wheel consistency diagnostics were not saved"
            assert max(abs(float(row["height_error_m"])) for row in rows) < .01
            assert max(abs(float(row["tilt_error_rad"])) for row in rows) < .01
            assert max(abs(float(row["wheel_x"]) - expected_x) for row in rows) < .01
            assert max(abs(float(row["wheel_y"]) - expected_y) for row in rows) < .01
            print(f"PASS: {len(rows)} wheel consistency records saved with bounded height/tilt residuals")


if __name__ == "__main__":
    main()
