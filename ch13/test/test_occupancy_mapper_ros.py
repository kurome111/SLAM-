#!/usr/bin/env python3
"""ROS integration: real SGBM, disk history, incremental map and reprojection.

Run with Humble and this workspace sourced (isolated localhost domain 108):
python3 test/test_occupancy_mapper_ros.py --binary bin/stereo_occupancy_mapper
No Gazebo, GUI, NumPy, or Python OpenCV dependency.
"""
import argparse
import os
import json
from pathlib import Path
import random
import signal
import subprocess
import sys
import tempfile
import time

os.environ["ROS_DOMAIN_ID"] = "108"
os.environ["ROS_LOCALHOST_ONLY"] = "1"

import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Path as RosPath
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from std_msgs.msg import String


def main():
    root = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--binary", type=Path,
                        default=root / "ros2_install/myslam/lib/myslam/stereo_occupancy_mapper")
    parser.add_argument("--output", type=Path, help="Optional JSON summary path")
    args = parser.parse_args()
    binary = args.binary.resolve()
    if not binary.is_file():
        parser.error(f"mapper executable does not exist: {binary}")
    rclpy.init()
    node = rclpy.create_node("test_occupancy_reprojection")
    durable = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    left = node.create_publisher(Image, "/stereo/left/image_rect", qos_profile_sensor_data)
    right = node.create_publisher(Image, "/stereo/right/image_rect", qos_profile_sensor_data)
    infos = [node.create_publisher(CameraInfo, f"/stereo/{side}/camera_info", qos_profile_sensor_data)
             for side in ("left", "right")]
    path_pub = node.create_publisher(RosPath, "/visual_slam/path", durable)
    maps = []
    diagnostics = []
    depth_diagnostics = []
    diag_sub = node.create_subscription(String, "/mapping/diagnostics", diagnostics.append, durable)
    depth_diag_sub = node.create_subscription(String, "/stereo/depth/diagnostics", depth_diagnostics.append, durable)
    subscription = node.create_subscription(OccupancyGrid, "/map", maps.append, durable)
    raw, filtered = [], []
    raw_sub = node.create_subscription(PointCloud2, "/stereo/depth/raw_points", raw.append, qos_profile_sensor_data)
    filtered_sub = node.create_subscription(PointCloud2, "/stereo/depth/filtered_points", filtered.append, qos_profile_sensor_data)
    width, height, disparity = 160, 120, 16
    rng = random.Random(7)
    pixels = bytes(rng.randrange(256) for _ in range(width * height))
    shifted = b"".join(pixels[y * width + disparity:(y + 1) * width] + bytes(disparity)
                        for y in range(height))
    images = []
    for side, data in zip(("left", "right"), (pixels, shifted)):
        msg = Image()
        msg.header.stamp.sec = 10
        msg.header.frame_id = f"stereo_{side}_optical_frame"
        msg.height, msg.width, msg.step = height, width, width
        msg.encoding = "mono8"
        msg.data = data
        images.append(msg)
    info = CameraInfo()
    info.width, info.height = width, height
    info.k = [80., 0., 79.5, 0., 80., 59.5, 0., 0., 1.]
    info.p = [80., 0., 79.5, 0., 0., 80., 59.5, 0., 0., 0., 1., 0.]
    path = RosPath()
    path.header.frame_id = "map"
    sample = PoseStamped()
    sample.header.frame_id = "map"
    sample.header.stamp.sec = 10
    sample.pose.orientation.w = 1.
    sample.pose.position.x, sample.pose.position.y = 2., 3.
    path.poses = [sample]

    def pump(seconds, publish_images=False):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            if publish_images:
                for publisher in infos:
                    publisher.publish(info)
                left.publish(images[0])
                right.publish(images[1])
            rclpy.spin_once(node, timeout_sec=0.05)

    def occupied_x(msg):
        return [msg.info.origin.position.x + (i % msg.info.width + .5) * msg.info.resolution
                for i, value in enumerate(msg.data) if value == 100]

    def values(message):
        return dict(item.split("=", 1) for item in message.data.split() if "=" in item)

    def wait_for(predicate, description, seconds=8):
        deadline = time.monotonic() + seconds
        while not predicate():
            assert proc.poll() is None, f"mapper exited while {description}"
            assert time.monotonic() < deadline, f"timeout: {description}"
            pump(.05)

    def find_diagnostic(start, **expected):
        return next((values(message) for message in diagnostics[start:]
                     if all(values(message).get(key) == str(value)
                            for key, value in expected.items())), None)

    def send_images(seconds):
        for image in images:
            image.header.stamp.sec = seconds
        # Repeat one exact timestamp to tolerate best-effort transport loss;
        # duplicate timestamps must never become extra historical scans.
        for _ in range(3):
            for publisher in infos:
                publisher.publish(info)
            left.publish(images[0])
            right.publish(images[1])
            pump(.08)

    with tempfile.TemporaryDirectory(prefix="myslam-map-ros-test-") as logdir:
        env = dict(os.environ, ROS_LOG_DIR=logdir)
        with tempfile.TemporaryFile(mode="w+") as log:
            proc = subprocess.Popen([str(binary), "--ros-args",
                "-p", "baseline:=0.4", "-p", "width:=12.0", "-p", "height:=8.0",
                "-p", "origin_x:=0.0", "-p", "origin_y:=0.0",
                "-p", "num_disparities:=32",
                "-p", "frame_stride:=1", "-p", "max_obstacle_height:=3.0",
                "-p", "filter_ground:=false", "-p", "max_mapping_scans:=2",
                "-p", f"mapping_archive_prefix:={logdir}/archive",
                "-p", f"dense_map_path:={logdir}/dense_map.ply"],
                env=env, stdout=log, stderr=subprocess.STDOUT)
            try:
                wait_for(lambda: left.get_subscription_count() and right.get_subscription_count()
                         and path_pub.get_subscription_count(), "ROS discovery")
                pump(2, True)
                assert proc.poll() is None, "mapper exited before test"
                assert not maps, "map was inserted without a matching pose"
                assert raw and filtered, "depth diagnostic topics were not published"
                assert depth_diagnostics and "sensitivity_limit_m=" in depth_diagnostics[-1].data
                assert 0 < filtered[-1].width <= raw[-1].width, "invalid filtered depth count"
                # No more images: this proves cached depth waits for its pose.
                path_pub.publish(path)
                wait_for(lambda: maps and occupied_x(maps[-1]), "building delayed observation")
                assert maps and occupied_x(maps[-1]), "no initial wall from stereo depth"
                old_x = occupied_x(maps[-1])
                assert max(old_x) < 5, "unexpected initial wall geometry"
                maps.clear()
                sample.pose.position.x += 5.
                path.poses = [sample]
                path_pub.publish(path)
                wait_for(lambda: maps and occupied_x(maps[-1]), "correcting the first observation")
                assert maps and occupied_x(maps[-1]), "pose correction did not republish map"
                new_x = occupied_x(maps[-1])
                assert min(new_x) > 5, "old occupied cells remained after correction"
                assert abs(min(new_x) - min(old_x) - 5.) < .1
                corrections = [msg.data for msg in diagnostics if "reason=pose_correction" in msg.data]
                assert corrections, "historical correction was not reported"
                assert any("corrected_scans=1" in msg and "max_translation_m=5" in msg for msg in corrections)
                assert any("removed_occupied_cells=0 " not in msg for msg in corrections), "old wall removal was not reported"

                # Six distinct image-time observations exceed a two-scan RAM
                # budget while preserving the first scan for later loop closure.
                appended = []
                for index, (x, y) in enumerate(((2., 1.5), (3.5, 1.5), (5., 1.5),
                                              (6.5, 1.5), (9.5, 5.5)), start=1):
                    next_pose = PoseStamped()
                    next_pose.header.frame_id = "map"
                    next_pose.header.stamp.sec = 10 + index
                    next_pose.pose.orientation.w = 1.
                    next_pose.pose.position.x, next_pose.pose.position.y = x, y
                    path.poses.append(next_pose)
                    path_pub.publish(path)
                    pump(.1)
                    start, map_start = len(diagnostics), len(maps)
                    send_images(10 + index)
                    wait_for(lambda: find_diagnostic(start, stored=index + 1, new_scans=1)
                             and len(maps) > map_start, f"accepting scan {index + 1}")
                    added = find_diagnostic(start, stored=index + 1, new_scans=1)
                    assert added["projected_scans"] == "1", added
                    assert added["replayed_scans"] == "0", added
                    assert added["incremental"] == "1", added
                    assert added["dropped_pending"] == "0", added
                    assert added["changed_cells"] != "0", "new observations no longer update the map"
                    appended.append(added)
                assert appended[-1]["stored"] == "6"
                assert appended[-1]["resident_scans"] == "2", appended[-1]
                assert appended[-1]["archived_scans"] == "4", appended[-1]
                assert int(appended[-1]["archive_bytes"]) > 0, appended[-1]
                assert any(file.stat().st_size > 0 for file in Path(logdir).glob("archive*")), "no archive was written"

                # Correct only the oldest, now archived scan. Its raw points
                # must be loaded and reprojected; every scan's votes are replayed
                # in time order so saturation semantics remain unchanged.
                before_correction = list(maps[-1].data)
                start, map_start = len(diagnostics), len(maps)
                path.poses[0].pose.position.x = 2.
                path.poses[0].pose.position.y = 6.
                path_pub.publish(path)
                wait_for(lambda: find_diagnostic(start, corrected_scans=1, projected_scans=1,
                                                replayed_scans=6, new_scans=0)
                         and len(maps) > map_start, "correcting an archived historical scan")
                archived_correction = find_diagnostic(start, corrected_scans=1, projected_scans=1,
                                                      replayed_scans=6, new_scans=0)
                assert archived_correction["incremental"] == "0", archived_correction
                assert archived_correction["dropped_pending"] == "0", archived_correction
                assert archived_correction["resident_scans"] == "2", archived_correction
                assert list(maps[-1].data) != before_correction, "archived scan correction did not change the map"
                assert int(archived_correction["replayed_votes"]) > 0, archived_correction

                # An identical complete path must not trigger another grid
                # publication or redo projection/replay work.
                start, map_start = len(diagnostics), len(maps)
                path_pub.publish(path)
                pump(2.2)
                assert diagnostics[start:], "no idle diagnostics"
                assert len(maps) == map_start, "identical path rebuilt the map"
                for idle in map(values, diagnostics[start:]):
                    for field in ("rebuilt", "new_scans", "corrected_scans", "projected_scans",
                                  "replayed_scans", "replayed_votes", "dropped_pending"):
                        assert idle[field] == "0", (field, idle)

                # Exercise the actual console tool against retained live topics.
                monitor_run = Path(logdir) / "monitor-run"
                monitor_run.mkdir()
                (monitor_run / "console.log").write_text("")
                with tempfile.TemporaryFile(mode="w+") as monitor_log:
                    monitor = subprocess.Popen([sys.executable,
                        str(root / "scripts/diagnose_mapping.py"),
                        "--run-dir", str(monitor_run), "--watch", "--live"],
                        env=env, stdout=monitor_log, stderr=subprocess.STDOUT)
                    try:
                        pump(3)
                        assert monitor.poll() is None, "live diagnostic monitor exited"
                        snapshot_path = monitor_run / "diagnostics/report.json"
                        assert snapshot_path.exists(), "monitor did not save a report"
                        snapshot = json.loads(snapshot_path.read_text())
                        assert snapshot["mapping"].get("stored") == "6", "monitor missed map diagnostics"
                        assert snapshot["mapping"].get("archived_scans") == "4", "monitor missed archived history"
                        assert "sensitivity_limit_m" in snapshot["depth"], "monitor missed depth diagnostics"
                    except Exception:
                        monitor_log.seek(0)
                        print(monitor_log.read())
                        raise
                    finally:
                        monitor.send_signal(signal.SIGINT)
                        try:
                            monitor.wait(timeout=5)
                        except subprocess.TimeoutExpired:
                            monitor.kill()
                            monitor.wait()
                print("PASS: delayed pose builds map; corrected pose moves wall by 5 m without new images")
                print("PASS: correction counts and old-wall removal reported; live monitor receives ROS topics and saves JSON")
                print("PASS: 6 scans exceed RAM budget 2; new observations update map and 4 scans are archived")
                print("PASS: archived oldest scan reprojects alone; all 6 cached scans replay; unchanged path does no work")
                summary = {"ros_domain_id": 108, "binary": str(binary),
                           "append_diagnostics": appended, "archived_correction": archived_correction,
                           "idle_diagnostics": values(diagnostics[-1]), "passed": True}
            except Exception:
                log.seek(0)
                print(log.read())
                raise
            finally:
                if proc.poll() is None:
                    proc.send_signal(signal.SIGINT)
                    try:
                        proc.wait(timeout=5)
                    except subprocess.TimeoutExpired:
                        proc.kill()
                        proc.wait()
                node.destroy_subscription(subscription)
                node.destroy_subscription(raw_sub)
                node.destroy_subscription(filtered_sub)
                node.destroy_subscription(diag_sub)
                node.destroy_subscription(depth_diag_sub)
                node.destroy_node()
                rclpy.shutdown()
            if proc.returncode:
                log.seek(0)
                print(log.read())
            assert proc.returncode == 0, f"mapper did not shut down cleanly: {proc.returncode}"
            dense = Path(logdir) / "dense_map.ply"
            header, data = dense.read_text().split("end_header\n", 1)
            points = [tuple(map(float, row.split())) for row in data.splitlines()]
            assert f"element vertex {len(points)}" in header and len(points) > 0
            # Signal from the archived, corrected scan and no residual points
            # at its original corrected x=7, y=3 location.
            assert any(1.5 < x < 2.5 and 5.6 < y < 6.4 for x, y, z in points)
            assert not any(6.6 < x < 7.4 and 3.45 < y < 3.85 for x, y, z in points)
            summary["dense_points"] = len(points)
            print(f"PASS: dense PLY contains {len(points)} points and the corrected archived observation")
            if args.output:
                args.output.parent.mkdir(parents=True, exist_ok=True)
                args.output.write_text(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
