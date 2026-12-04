#!/usr/bin/env python3
"""Read synchronized Gazebo/TF samples; optionally run a small low-speed test.

Use system Python (-s) after sourcing ROS and this workspace. Gazebo ground
truth is used only for evaluation, never as input to the VINS estimator.
"""
import argparse
import atexit
import json
import math
from pathlib import Path
import time


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run-dir", type=Path, required=True)
    parser.add_argument("--motion", action="store_true", help="Drive 0.3 m, turn slowly, then reverse 0.3 m")
    args = parser.parse_args()
    from gz.transport13 import Node
    from gz.msgs10.pose_v_pb2 import Pose_V
    import rclpy
    from rclpy.parameter import Parameter
    from rclpy.time import Time
    from rclpy.duration import Duration
    from rclpy.qos import QoSProfile, DurabilityPolicy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import OccupancyGrid, Path as RosPath
    from std_msgs.msg import UInt8, String
    from tf2_ros import Buffer, TransformListener

    rclpy.init()
    node = rclpy.create_node("validate_vins_sim", parameter_overrides=[Parameter("use_sim_time", value=True)])
    buffer = Buffer(cache_time=Duration(seconds=30)); listener = TransformListener(buffer, node)
    transport = Node(); truth = []; samples = []; values = {}; subscriptions = []

    def capture(message):
        for pose in message.pose:
            if pose.name == "stereo_robot":
                truth.append((message.header.stamp.sec + message.header.stamp.nsec * 1e-9, pose))
    assert transport.subscribe(Pose_V, "/world/stereo_lab/dynamic_pose/info", capture)
    atexit.register(transport.unsubscribe, "/world/stereo_lab/dynamic_pose/info")
    durable = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    for topic, typ in (("/map", OccupancyGrid), ("/visual_slam/path", RosPath),
                       ("/visual_slam/status", UInt8), ("/vins/diagnostics", String)):
        subscriptions.append(node.create_subscription(typ, topic,
            lambda message, key=topic: values.__setitem__(key, message), durable))
    publisher = node.create_publisher(Twist, "/cmd_vel", 10)
    phase = "waiting"; last_sample = -1

    def yaw(q):
        return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))

    def wrapped(a):
        return math.atan2(math.sin(a), math.cos(a))

    def spin():
        nonlocal last_sample
        rclpy.spin_once(node, timeout_sec=.03)
        if not truth or not buffer.can_transform("map", "base_footprint", Time()): return
        newest_tf = buffer.lookup_transform("map", "base_footprint", Time())
        tf_stamp = Time.from_msg(newest_tf.header.stamp).nanoseconds / 1e9
        selected = next((item for item in reversed(truth)
                         if last_sample + .049 < item[0] <= tf_stamp - .05), None)
        if selected is None: return
        t, pose = selected
        try:
            estimated = buffer.lookup_transform("map", "base_footprint", Time(seconds=t)).transform
        except Exception:
            return
        q = estimated.rotation
        roll = math.atan2(2*(q.w*q.x+q.y*q.z), 1-2*(q.x*q.x+q.y*q.y))
        pitch = math.asin(max(-1., min(1., 2*(q.w*q.y-q.z*q.x))))
        samples.append({"time": t, "phase": phase,
            "truth_x": pose.position.x, "truth_y": pose.position.y,
            "truth_yaw": yaw(pose.orientation),
            "estimated_x": estimated.translation.x, "estimated_y": estimated.translation.y,
            "estimated_yaw": yaw(q), "estimated_z": estimated.translation.z,
            "position_error_m": math.hypot(estimated.translation.x-pose.position.x, estimated.translation.y-pose.position.y),
            "yaw_error_deg": math.degrees(wrapped(yaw(q)-yaw(pose.orientation))),
            "roll_deg": math.degrees(roll), "pitch_deg": math.degrees(pitch)})
        last_sample = t

    deadline = time.monotonic() + 60
    while time.monotonic() < deadline:
        spin()
        if samples and "/map" in values and "/visual_slam/path" in values: break
    assert samples and "/map" in values, "Live topics not ready"

    def run(name, linear, angular, seconds):
        nonlocal phase
        phase = name
        start = truth[-1][0]; deadline = time.monotonic() + max(60, seconds * 20)
        command = Twist(); command.linear.x = float(linear); command.angular.z = float(angular)
        while truth[-1][0] - start < seconds:
            assert time.monotonic() < deadline, "Simulation stalled"
            if args.motion: publisher.publish(command)
            spin()
        print(f"Completed {name}: sim={truth[-1][0]:.3f}", flush=True)

    try:
        run("stationary", 0, 0, 8)
        if args.motion:
            run("forward", .1, 0, 3)
            run("stop", 0, 0, .7)
            run("left", 0, .2, 2)
            run("stop", 0, 0, .7)
            run("reverse", -.1, 0, 3)
            run("final_stop", 0, 0, 1)
    finally:
        if args.motion:
            for _ in range(5):
                publisher.publish(Twist())
                rclpy.spin_once(node, timeout_sec=.02)

    still = [s for s in samples if s["phase"] == "stationary"]
    report = {"samples": len(samples), "motion": args.motion,
        "stationary_max_position_error_m": max(s["position_error_m"] for s in still),
        "stationary_max_yaw_error_deg": max(abs(s["yaw_error_deg"]) for s in still),
        "max_position_error_m": max(s["position_error_m"] for s in samples),
        "max_yaw_error_deg": max(abs(s["yaw_error_deg"]) for s in samples),
        "max_tilt_deg": max(max(abs(s["roll_deg"]), abs(s["pitch_deg"])) for s in samples),
        "path_poses": len(values["/visual_slam/path"].poses),
        "occupied_cells": sum(value == 100 for value in values["/map"].data),
        "vins_diagnostics": values.get("/vins/diagnostics", String()).data,
        "latest_status": values.get("/visual_slam/status", UInt8()).data,
        "limitations": "Short test only; does not establish long-route accuracy or loop correctness."}
    if args.motion:
        forward = [s for s in samples if s["phase"] == "forward"]
        left = [s for s in samples if s["phase"] == "left"]
        report["actual_forward_distance_m"] = math.hypot(
            forward[-1]["truth_x"]-forward[0]["truth_x"], forward[-1]["truth_y"]-forward[0]["truth_y"])
        report["actual_left_turn_rad"] = wrapped(left[-1]["truth_yaw"]-left[0]["truth_yaw"])
    output = args.run_dir / "diagnostics"; output.mkdir(parents=True, exist_ok=True)
    label = "vins_motion" if args.motion else "vins_stationary"
    (output / (label + ".json")).write_text(json.dumps(report, indent=2))
    (output / (label + "_samples.json")).write_text(json.dumps(samples))
    print(json.dumps(report, indent=2), flush=True)
    transport.unsubscribe("/world/stereo_lab/dynamic_pose/info")
    node.destroy_node(); rclpy.shutdown()
    assert report["stationary_max_position_error_m"] < .10, "Excessive stationary drift"
    assert report["stationary_max_yaw_error_deg"] < 2, "Excessive stationary heading error"
    assert report["max_position_error_m"] < .15 and report["max_yaw_error_deg"] < 5
    assert report["max_tilt_deg"] < 2
    assert report["path_poses"] > 20 and report["occupied_cells"] > 0
    assert report["latest_status"] == 1
    if args.motion:
        assert report["actual_forward_distance_m"] > .15
        assert report["actual_left_turn_rad"] > .2
    print("PASS: synchronized VINS/Gazebo pose, map history and status", flush=True)


if __name__ == "__main__":
    main()
