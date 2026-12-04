"""Run the chapter's shared mapping route with official stereo-IMU ORB-SLAM3."""
import argparse
import csv
from datetime import datetime
import json
import math
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import time

from mapping_depth_config import add_depth_mode_argument, resolve_depth_mode
from mapping_route import (
    DEFAULT_ROUTE, PROJECT, STOP_CLEARANCE, TRUTH_POSE_TOPIC, WORLD, Pilot,
    angle_difference, clearance_function,
    drive, load_route, save_grid, stop_process, validate_route,
)


def initialize_inertial(rclpy, node, pilot, sim, clearance, timeout):
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from std_msgs.msg import Bool

    ready = False

    def on_ready(message):
        nonlocal ready
        ready = message.data

    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    subscription = node.create_subscription(Bool, "/orb_slam3/inertial_ready", on_ready, qos)
    origin = heading = start_stamp = last_stamp = None
    no_tracking_since = None
    goal = 0.30
    deadline = time.monotonic() + timeout
    try:
        while True:
            rclpy.spin_once(node, timeout_sec=0.10)
            if sim.poll() is not None:
                raise RuntimeError("仿真在 ORB 初始化期间退出")
            if pilot.clock_reset:
                raise RuntimeError("仿真时钟已重置")
            now, truth, stamp = time.monotonic(), pilot.truth, pilot.clock
            if origin is None and now >= deadline:
                raise RuntimeError("ORB-SLAM3 等待第一批跟踪位姿超时，请查看日志")
            if start_stamp is not None and stamp - start_stamp > 55_000_000_000:
                raise RuntimeError("ORB-SLAM3 惯性初始化超过 55 仿真秒，请查看日志")
            if (truth is None or stamp is None or now - pilot.last_clock >= 5
                    or now - truth[0] >= 5 or pilot.status != 1):
                pilot.send()
                if no_tracking_since is None:
                    no_tracking_since = now
                if origin is not None and now - no_tracking_since > 60:
                    raise RuntimeError("ORB-SLAM3 初始化期间连续 60 秒跟踪或仿真数据不可用")
                continue
            no_tracking_since = None
            if last_stamp is not None and stamp - last_stamp < 50_000_000:
                continue
            last_stamp = stamp
            x, y, yaw = truth[1]
            if origin is None:
                origin, heading, start_stamp = (x, y), yaw, stamp
                print("ORB-SLAM3 初始化：车头保持朝向 A，短距离往返采集惯性信息。", flush=True)
            if clearance(x, y) < STOP_CLEARANCE:
                raise RuntimeError("ORB-SLAM3 初始化期间靠近障碍物，已停车")
            c, s = math.cos(heading), math.sin(heading)
            dx, dy = x - origin[0], y - origin[1]
            distance, lateral = c * dx + s * dy, -s * dx + c * dy
            if ready:
                goal = 0.0
                if abs(distance) <= 0.055 and abs(lateral) <= 0.10:
                    pilot.send()
                    print("ORB-SLAM3 惯性初始化就绪，开始按原航点建图。", flush=True)
                    return
            elif abs(goal - distance) <= 0.09:
                goal = -1.12 if goal > 0 else 0.30
            error = goal - distance
            forward = max(-0.25, min(0.25, 1.2 * error))
            target_yaw = heading - math.copysign(1.0, error) * math.atan2(lateral, 0.65)
            turn = max(-0.28, min(0.28, 1.8 * angle_difference(target_yaw, yaw)))
            pilot.send(forward, turn)
    finally:
        node.destroy_subscription(subscription)


def run(args, route, clearance, executable, vocabulary):
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.transport13 import Node as GazeboNode

    args.output.mkdir(parents=True, exist_ok=True)
    directory = Path(tempfile.mkdtemp(prefix=datetime.now().strftime("%Y%m%d-%H%M%S-"), dir=args.output))
    output = directory / "output"
    console_path = directory / "console.log"
    log_dir = directory / "ros"
    log_dir.mkdir()
    os.environ.update({
        "ROS_DOMAIN_ID": str(160 + os.getpid() % 45),
        "ROS_LOCALHOST_ONLY": "1",
        "GZ_PARTITION": f"ch13-orb-mapping-route-{directory.name}",
        "ROS_LOG_DIR": str(log_dir),
        "LIBGL_ALWAYS_SOFTWARE": "1",
        "QT_QPA_PLATFORM": "xcb",
        "OPENBLAS_NUM_THREADS": "1",
        "OMP_NUM_THREADS": "1",
        "OPENCV_FOR_THREADS_NUM": "1",
    })
    env = os.environ.copy()
    shutil.copyfile(args.route, directory / "route.json")
    print(f"ORB-SLAM3（双目＋IMU）结果目录：{directory}\n建图深度模式：{args.depth_mode}", flush=True)

    launch = [
        "ros2", "launch", str(PROJECT / "launch/orb_mapping_route.launch.py"),
        f"world:={WORLD}", "use_nav2:=false", f"use_rviz:={str(not args.no_rviz).lower()}",
        f"gazebo_gui:={str(args.gazebo_gui).lower()}", f"output_dir:={output}",
        f"dense_map_path:={output / 'dense_map.ply'}", f"mapping_depth_mode:={args.depth_mode}",
        f"orb_executable:={executable}", f"orb_vocabulary:={vocabulary}",
        f"orb_settings:={PROJECT / 'config/orb_gazebo_stereo_imu.yaml'}",
    ]
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    status, grid_saved = "failed", False
    sim = node = pilot = truth = None
    try:
        node = rclpy.create_node("orb_mapping_route")
        pilot = Pilot(node)
        truth = GazeboNode()
        truth.subscribe(Pose_V, TRUTH_POSE_TOPIC, pilot.on_pose)
        with console_path.open("w") as console, (directory / "waypoints.csv").open(
                "w", newline="", buffering=1) as progress:
            sim = subprocess.Popen(launch, stdout=console, stderr=subprocess.STDOUT,
                                   cwd=PROJECT, env=env, start_new_session=True)
            print("等待 ORB-SLAM3 和 Gazebo 初始化，Ctrl+C 保存已扫区域。", flush=True)
            initialize_inertial(rclpy, node, pilot, sim, clearance, args.startup_timeout)
            drive(rclpy, node, pilot, route, args, sim, clearance, csv.writer(progress))
        status = "complete"
    except KeyboardInterrupt:
        status = "interrupted"
        print("正在停止并保存已扫区域。", flush=True)
    finally:
        if pilot is not None:
            for _ in range(4):
                pilot.send()
                time.sleep(0.075)
        try:
            if sim is not None and sim.poll() is None and pilot.has_map:
                grid_saved = save_grid(directory, env)
        finally:
            stop_process(sim, 35)
            if truth is not None:
                truth.unsubscribe(TRUTH_POSE_TOPIC)
            if node is not None:
                node.destroy_node()
            rclpy.shutdown()
        cloud = output / "dense_map.ply"
        trajectory = output / "orb_camera_trajectory_map.txt"
        files = {
            "occupancy_map": directory / "map.yaml" if grid_saved else None,
            "dense_map": cloud if cloud.is_file() else None,
            "camera_trajectory": trajectory if trajectory.is_file() else None,
        }
        if status == "complete" and not all(files.values()):
            status = "failed"
        (directory / "status.json").write_text(json.dumps({
            "status": status, "backend": "orb_slam3", "requested_waypoints": len(route),
            "depth_mode": args.depth_mode,
            **{key: str(path) if path else None for key, path in files.items()},
        }, ensure_ascii=False, indent=2) + "\n")
        for label, path in zip(("二维地图", "稠密点云", "左目轨迹"), files.values()):
            if path:
                print(f"{label}：{path}", flush=True)
        print(f"状态：{status}，日志：{console_path}", flush=True)
    return {"complete": 0, "interrupted": 130, "failed": 1}[status]


def main():
    parser = argparse.ArgumentParser(description="用官方 ORB-SLAM3 双目＋IMU 跑指定的 Gazebo 建图路线")
    parser.add_argument("--route", type=Path, default=DEFAULT_ROUTE, help="航点 JSON")
    parser.add_argument("--limit", type=int, help="只跑前 N 个航点")
    parser.add_argument("--gazebo-gui", action="store_true", help="同时打开 Gazebo 窗口")
    parser.add_argument("--no-rviz", action="store_true", help="关闭 RViz")
    parser.add_argument("--check", action="store_true", help="只做路线检查")
    parser.add_argument("--speed", type=float, default=0.20, help="最大直行速度，m/s")
    parser.add_argument("--turn", type=float, default=0.40, help="最大转速，rad/s")
    parser.add_argument("--startup-timeout", type=float, default=150, help="等待首批跟踪位姿的墙钟超时，秒")
    parser.add_argument("--output", type=Path, default=PROJECT / "results/mapping-route-orb")
    add_depth_mode_argument(parser)
    args = parser.parse_args()
    if not (0.04 <= args.speed <= 0.28 and 0.10 <= args.turn <= 0.60 and
            math.isfinite(args.startup_timeout) and args.startup_timeout > 0):
        parser.error("速度范围 0.04–0.28 m/s，转速范围 0.10–0.60 rad/s，超时必须为正")
    try:
        args.depth_mode = resolve_depth_mode(PROJECT, args.depth_mode)
        args.route = args.route.expanduser().resolve()
        args.output = args.output.expanduser().resolve()
        clearance = clearance_function()
        route = load_route(args.route, args.limit)
        length, minimum = validate_route(route, clearance)
        print(f"路线：{len(route)} 个航点，{length:.1f} m，静态碰撞间距至少约 {minimum:.2f} m", flush=True)
        if args.check:
            print(f"建图深度模式：{args.depth_mode}")
            for index, point in enumerate(route, 1):
                print(f"{index:02} {point.name} ({point.x:.2f}, {point.y:.2f})")
            return 0
        if (not args.no_rviz or args.gazebo_gui) and not os.getenv("DISPLAY"):
            parser.error("没有 X11 显示，请加 --no-rviz 并省略 --gazebo-gui")
        if not shutil.which("ros2"):
            parser.error("需要已安装的 ROS 2 Humble 环境")
        executable = PROJECT / "orb_adapter/install/lib/myslam/orb_stereo_imu_node"
        vocabulary = Path(os.environ.get("CH13_ORB_VOCABULARY") or
                          PROJECT.parent / "3rdparty/ORB_SLAM3/Vocabulary/ORBvoc.txt").expanduser()
        if not vocabulary.is_file():
            raise RuntimeError(f"缺少 ORB 词典 {vocabulary}，请先运行 ./run.sh orb-build")
        if not os.access(executable, os.X_OK):
            raise RuntimeError("ORB ROS 2 节点尚未编译，请先运行 ./run_mapping_route_orb.sh --build")
        return run(args, route, clearance, executable, vocabulary.resolve())
    except (ValueError, KeyError, OSError, RuntimeError, ImportError) as exc:
        parser.exit(1, f"ORB 路线停止：{exc}\n")


if __name__ == "__main__":
    raise SystemExit(main())
