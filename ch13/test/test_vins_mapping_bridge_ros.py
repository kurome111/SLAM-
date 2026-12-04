#!/usr/bin/env python3
"""Synthetic ROS integration: official topic contracts -> TF and image history.

Run in a separate ROS_DOMAIN_ID after sourcing the installed workspace.
No Gazebo and no motion commands; the official estimator is tested separately.
"""
import math
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time

import rclpy
from ament_index_python.packages import get_package_prefix
from rclpy.qos import QoSProfile, DurabilityPolicy
from rclpy.time import Time
from geometry_msgs.msg import TransformStamped, PoseStamped
from nav_msgs.msg import Odometry, Path as RosPath
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image
from tf2_ros import Buffer, TransformListener, StaticTransformBroadcaster


def stamp(seconds):
    return Time(seconds=seconds).to_msg()


def main():
    rclpy.init()
    node = rclpy.create_node("test_vins_mapping_bridge")
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    broadcaster = StaticTransformBroadcaster(node)
    transforms = []
    for parent, child, xyz in (("odom", "base_footprint", (0., 0., 0.)),
                               ("base_footprint", "imu_link", (0., 0., .11)),
                               ("imu_link", "stereo_left_optical_frame", (.19, .05, .10))):
        transform = TransformStamped()
        transform.header.frame_id = parent
        transform.child_frame_id = child
        transform.transform.translation.x, transform.transform.translation.y, transform.transform.translation.z = xyz
        transform.transform.rotation.w = 1.
        if child == "stereo_left_optical_frame":
            q = transform.transform.rotation
            q.x = q.z = -.5
            q.y = q.w = .5
        transforms.append(transform)
    broadcaster.sendTransform(transforms)
    odom_pub = node.create_publisher(Odometry, "/vins_estimator/odometry", 10)
    key_pub = node.create_publisher(Odometry, "/vins_estimator/keyframe_pose", 10)
    loop_pub = node.create_publisher(RosPath, "/loop_fusion/pose_graph_path", 10)
    image_pub = node.create_publisher(Image, "/stereo/left/image_rect", 10)
    clock_pub = node.create_publisher(Clock, "/clock", 10)
    latest = {}
    sub = node.create_subscription(RosPath, "/visual_slam/path",
        lambda message: latest.__setitem__("path", message),
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def spin(duration):
        deadline = time.monotonic() + duration
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.02)

    def odometry(t, x):
        message = Odometry()
        message.header.frame_id = "world"
        message.header.stamp = stamp(t)
        message.pose.pose.position.x = x
        message.pose.pose.orientation.w = 1.
        return message

    def send(t, x):
        clock = Clock(); clock.clock = stamp(t); clock_pub.publish(clock)
        odom_pub.publish(odometry(t, x))
        spin(.15)

    with tempfile.TemporaryDirectory(prefix="myslam-vins-bridge-test-") as output:
        log = open(Path(output) / "node.log", "w")
        executable = Path(get_package_prefix("myslam")) / "lib/myslam/vins_mapping_bridge"
        proc = subprocess.Popen([str(executable),
            "--ros-args", "-p", "use_sim_time:=true", "-p", "initial_map_yaw:=0.5",
            "-p", f"output_dir:={output}"], stdout=log, stderr=subprocess.STDOUT)
        try:
            deadline = time.monotonic() + 10
            while odom_pub.get_subscription_count() == 0 or image_pub.get_subscription_count() == 0:
                assert proc.poll() is None, "Bridge exited"
                assert time.monotonic() < deadline, "Discovery timeout"
                spin(.05)
            spin(.3)
            for t in (1., 1.05, 1.1, 1.15, 1.2, 1.4, 1.7):
                message = Image(); message.header.stamp = stamp(t); image_pub.publish(message)
                spin(.06)
            spin(.2)
            send(1., 0.)
            send(1.1, .1)
            spin(1.2)
            assert "path" in latest
            poses = {round(Time.from_msg(p.header.stamp).nanoseconds / 1e9, 2): p.pose
                     for p in latest["path"].poses}
            assert set(poses) == {1., 1.05, 1.1}, poses.keys()
            initial = poses[1.].position
            assert abs(initial.x - (.19*math.cos(.5)-.05*math.sin(.5))) < 1e-6
            assert abs(initial.y - (.19*math.sin(.5)+.05*math.cos(.5))) < 1e-6
            assert abs(initial.z - .21) < 1e-6
            assert abs((poses[1.05].position.x-initial.x)-.05*math.cos(.5)) < 1e-6
            for t, x in ((1., 0.), (1.1, .1)):
                key_pub.publish(odometry(t, x))
            spin(.2)
            path = RosPath(); path.header.frame_id = "world"
            for t, x in ((1., 0.), (1.1, .2)):
                p = PoseStamped(); raw = odometry(t, x)
                p.header = raw.header; p.pose = raw.pose.pose; path.poses.append(p)
            loop_pub.publish(path)
            spin(.2)
            send(1.2, .2)
            send(1.7, 1.)
            spin(1.2)
            poses = {round(Time.from_msg(p.header.stamp).nanoseconds / 1e9, 2): p.pose
                     for p in latest["path"].poses}
            assert 1.4 not in poses, "Excessive VIO gap was interpolated"
            assert abs((poses[1.1].position.x-initial.x)-.2*math.cos(.5)) < 1e-6
            assert abs((poses[1.05].position.x-initial.x)-.1*math.cos(.5)) < 1e-6
            assert abs((poses[1.2].position.y-initial.y)-.3*math.sin(.5)) < 1e-6
            transform = buffer.lookup_transform("map", "base_footprint", Time()).transform
            yaw = math.atan2(2*(transform.rotation.w*transform.rotation.z+transform.rotation.x*transform.rotation.y),
                             1-2*(transform.rotation.y**2+transform.rotation.z**2))
            assert abs(yaw-.5) < 1e-6
            assert abs(transform.translation.x-1.1*math.cos(.5)) < 1e-6
            print("PASS: initial yaw / optical extrinsics / image-time interpolation / historical loop correction / TF / gap rejection")
        finally:
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)
                try: proc.wait(timeout=8)
                except subprocess.TimeoutExpired:
                    proc.kill(); proc.wait()
            log.close()
            if proc.returncode:
                print((Path(output) / "node.log").read_text())
        assert proc.returncode == 0, "Bridge did not shut down cleanly"
        assert (Path(output) / "vins_camera_trajectory_map.txt").is_file()
    node.destroy_node(); rclpy.shutdown()


if __name__ == "__main__":
    main()
