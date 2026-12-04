#!/usr/bin/env python3
"""Headless Harmonic dynamics check in an isolated Gazebo partition.

Source Humble, then run:
python3 -s test/test_four_wheel_sim.py --output /tmp/myslam-four-wheel-test
Uses the actual URDF, DiffDrive and JointStatePublisher, without rendering or
SLAM. It does not connect to or move a robot in another Gazebo partition.
The -s flag selects system Python packages, avoiding pip protobuf ABI conflicts.
"""
import argparse
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time
import xml.etree.ElementTree as ET


def angles(q):
    return (math.atan2(2 * (q.w*q.x + q.y*q.z), 1 - 2 * (q.x*q.x + q.y*q.y)),
            math.asin(max(-1., min(1., 2 * (q.w*q.y - q.z*q.x)))),
            math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z)))


def wrapped(value):
    return math.atan2(math.sin(value), math.cos(value))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=Path("/tmp/myslam-four-wheel-test"))
    parser.add_argument("--with-imu", action="store_true",
                        help="Also validate actual body IMU gravity, rate and integrated turning")
    args = parser.parse_args()
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=True)
    os.environ["GZ_PARTITION"] = f"myslam-four-wheel-test-{os.getpid()}"
    os.environ["GZ_LOG_PATH"] = str(output / "gz-logs")
    # Set partition before constructing the Transport node.
    from gz.transport13 import Node
    from gz.msgs10.clock_pb2 import Clock
    from gz.msgs10.model_pb2 import Model
    from gz.msgs10.odometry_pb2 import Odometry
    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.msgs10.twist_pb2 import Twist
    from gz.msgs10.imu_pb2 import IMU

    source = Path(__file__).resolve().parents[1] / "urdf/stereo_robot.urdf.xacro"
    urdf = output / "robot.urdf"
    subprocess.run(["xacro", str(source), "-o", str(urdf)], check=True)
    converted = subprocess.run(["gz", "sdf", "-p", str(urdf)], check=True,
                               stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    (output / "conversion.log").write_text(converted.stderr)
    model = ET.fromstring(converted.stdout).find("model")
    assert model is not None
    for link in model.findall("link"):
        sensors = [s for s in link.findall("sensor")
                   if not (args.with_imu and s.get("type") == "imu")]
        for element in sensors + list(link.findall("visual")):
            link.remove(element)
    ET.SubElement(model, "pose").text = "0 0 0.08 0 0 0"
    world = ET.fromstring('''<sdf version="1.9"><world name="four_wheel_test">
      <physics name="physics" type="ignored"><max_step_size>0.001</max_step_size>
        <real_time_factor>1.0</real_time_factor></physics>
      <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
      <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
      <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
      <model name="ground"><static>true</static><link name="ground_link">
        <collision name="ground_collision"><geometry><plane><normal>0 0 1</normal>
          <size>20 20</size></plane></geometry></collision>
      </link></model></world></sdf>''')
    world.find("world").append(model)
    if args.with_imu:
        ET.SubElement(world.find("world"), "plugin", {
            "filename": "gz-sim-imu-system", "name": "gz::sim::systems::Imu"})
    world_file = output / "test.world"
    ET.ElementTree(world).write(world_file, encoding="unicode")

    node = Node()
    latest, poses = {}, []
    imu_samples = []

    def imu_callback(msg):
        record = {"time": msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9,
                  "gz": msg.angular_velocity.z,
                  "ax": msg.linear_acceleration.x,
                  "ay": msg.linear_acceleration.y,
                  "az": msg.linear_acceleration.z}
        latest["imu"] = record
        imu_samples.append(record)

    def pose_callback(msg):
        for pose in msg.pose:
            if pose.name == "stereo_robot":
                roll, pitch, yaw = angles(pose.orientation)
                record = {"time": msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9,
                          "x": pose.position.x, "y": pose.position.y, "z": pose.position.z,
                          "roll": roll, "pitch": pitch, "yaw": yaw}
                latest["pose"] = record
                poses.append(record)

    def joint_callback(msg):
        latest["joints"] = {j.name: j.axis1.position for j in msg.joint}

    node.subscribe(Pose_V, "/world/four_wheel_test/dynamic_pose/info", pose_callback)
    node.subscribe(Clock, "/clock", lambda m: latest.__setitem__("time", m.sim.sec + m.sim.nsec * 1e-9))
    node.subscribe(Model, "/joint_states", joint_callback)
    node.subscribe(Odometry, "/odom", lambda m: latest.__setitem__("odom", {
        "x": m.pose.position.x, "y": m.pose.position.y, "yaw": angles(m.pose.orientation)[2]}))
    if args.with_imu:
        node.subscribe(IMU, "/imu", imu_callback)
    publisher = node.advertise("/cmd_vel", Twist)
    phases = {}

    def wait_ready():
        deadline = time.monotonic() + 15
        required = ("time", "pose", "joints", "odom", "imu") if args.with_imu else ("time", "pose", "joints", "odom")
        while not all(key in latest for key in required):
            assert proc.poll() is None, "Gazebo exited; inspect simulator.log"
            assert time.monotonic() < deadline, "Gazebo topics did not become ready"
            time.sleep(.02)

    def run_phase(name, linear, angular, duration):
        start = latest["time"]
        deadline = time.monotonic() + max(10., duration * 10.)
        message = Twist()
        message.linear.x, message.angular.z = float(linear), float(angular)
        while latest["time"] - start < duration:
            assert proc.poll() is None, "Gazebo exited during motion"
            assert time.monotonic() < deadline, "Simulation clock stalled"
            publisher.publish(message)
            time.sleep(.02)
        phases[name] = {key: dict(latest[key]) for key in ("pose", "joints", "odom")}
        print(f"Completed {name}: t={latest['time']:.3f}", flush=True)

    with (output / "simulator.log").open("w") as log:
        proc = subprocess.Popen(["gz", "sim", "-s", "-r", str(world_file)],
                                stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            wait_ready()
            run_phase("settled", 0, 0, 1.)
            run_phase("forward", .1, 0, 2.)
            run_phase("forward_stop", 0, 0, .4)
            run_phase("reverse", -.1, 0, 2.)
            run_phase("reverse_stop", 0, 0, .4)
            run_phase("left_turn", 0, .2, 2.)
            run_phase("left_stop", 0, 0, .4)
            run_phase("right_turn", 0, -.2, 2.)
            run_phase("right_stop", 0, 0, .4)
        finally:
            publisher.publish(Twist())
            if proc.poll() is None:
                os.killpg(proc.pid, signal.SIGINT)
                try:
                    proc.wait(timeout=8)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid, signal.SIGKILL)
                    proc.wait()

    start, forward = phases["settled"], phases["forward_stop"]
    reverse = phases["reverse_stop"]
    left, right = phases["left_stop"], phases["right_stop"]
    wheel_names = {f"{position}_{side}_wheel_joint" for position in ("front", "rear")
                   for side in ("left", "right")}
    forward_wheels = {name: forward["joints"][name] - start["joints"][name] for name in wheel_names}
    left_wheels = {name: left["joints"][name] - reverse["joints"][name] for name in wheel_names}
    trace = [p for p in poses if p["time"] >= start["pose"]["time"]]
    report = {
        "forward_distance_m": forward["pose"]["x"] - start["pose"]["x"],
        "forward_odom_m": forward["odom"]["x"] - start["odom"]["x"],
        "return_distance_m": math.hypot(reverse["pose"]["x"] - start["pose"]["x"],
                                        reverse["pose"]["y"] - start["pose"]["y"]),
        "left_turn_rad": wrapped(left["pose"]["yaw"] - reverse["pose"]["yaw"]),
        "left_turn_odom_rad": wrapped(left["odom"]["yaw"] - reverse["odom"]["yaw"]),
        "return_yaw_error_rad": wrapped(right["pose"]["yaw"] - reverse["pose"]["yaw"]),
        "max_roll_deg": math.degrees(max(abs(p["roll"]) for p in trace)),
        "max_pitch_deg": math.degrees(max(abs(p["pitch"]) for p in trace)),
        "max_ground_height_error_m": max(abs(p["z"]) for p in trace),
        "forward_wheel_angles_rad": forward_wheels,
        "left_turn_wheel_angles_rad": left_wheels,
        "model_pose_samples": len(trace),
    }
    if args.with_imu:
        end_still = start["pose"]["time"]
        still = [s for s in imu_samples if end_still - .5 <= s["time"] <= end_still]
        turning = [s for s in imu_samples
                   if reverse["pose"]["time"] <= s["time"] <= left["pose"]["time"]]
        assert len(still) > 50 and len(turning) > 100, "Insufficient IMU samples"
        integrated = sum(.5 * (a["gz"] + b["gz"]) * (b["time"] - a["time"])
                         for a, b in zip(turning, turning[1:]))
        rate = (len(turning) - 1) / (turning[-1]["time"] - turning[0]["time"])
        gravity = sum(s["az"] for s in still) / len(still)
        report["imu"] = {"samples": len(imu_samples), "turn_rate_hz": rate,
                         "stationary_acceleration_z_mps2": gravity,
                         "integrated_left_turn_rad": integrated,
                         "turn_error_rad": integrated - report["left_turn_rad"]}
        assert 180 < rate < 220, "Unexpected IMU simulation-time rate"
        assert abs(gravity - 9.8) < .1, "IMU must include gravity with body-up Z"
        assert abs(report["imu"]["turn_error_rad"]) < .02, "Gyroscope disagrees with actual chassis rotation"
        (output / "imu_samples.json").write_text(json.dumps(imu_samples))
    (output / "report.json").write_text(json.dumps(report, indent=2))
    (output / "phases.json").write_text(json.dumps(phases, indent=2))
    print(json.dumps(report, indent=2))
    assert set(start["joints"]) == wheel_names, "Expected four published wheel joints"
    assert all(value > 1. for value in forward_wheels.values()), "A wheel did not drive forward"
    assert max(forward_wheels.values()) - min(forward_wheels.values()) < .05, "Wheels disagree during straight motion"
    assert all(value < -.3 if "_left_" in name else value > .3 for name, value in left_wheels.items())
    assert .15 < report["forward_distance_m"] < .25, "Incorrect forward motion"
    assert abs(report["forward_distance_m"] - report["forward_odom_m"]) < .02, "Straight-line wheel slip too large"
    assert report["return_distance_m"] < .03
    assert .25 < report["left_turn_rad"] < .50, "Skid-steer turn did not follow command"
    assert abs(report["left_turn_rad"] - report["left_turn_odom_rad"]) < .06, "Turning odometry disagrees with model truth"
    assert abs(report["return_yaw_error_rad"]) < .04
    assert report["max_roll_deg"] < 2 and report["max_pitch_deg"] < 2
    assert report["max_ground_height_error_m"] < .005
    print("PASS: four driven wheels, straight/reverse motion, both turns, odometry and body stability")


if __name__ == "__main__":
    main()
