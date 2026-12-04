#!/usr/bin/env python3
"""Drive a saved survey route in an isolated stereo_lab simulation."""
import argparse
from collections import deque
import csv
from dataclasses import dataclass
from datetime import datetime
import json
import math
import os
from pathlib import Path
import shutil
import signal
import subprocess
import tempfile
import time
import xml.etree.ElementTree as ET

from mapping_depth_config import add_depth_mode_argument, resolve_depth_mode

PROJECT = Path(__file__).resolve().parents[1]
WORLD = PROJECT / "worlds/stereo_lab.world"
DEFAULT_ROUTE = PROJECT / "config/stereo_lab_mapping_route.json"
TRUTH_POSE_TOPIC = "/world/stereo_lab/dynamic_pose/info"
ROUTE_CLEARANCE = 0.50
STOP_CLEARANCE = 0.35
POSITION_TOLERANCE = 0.10
POSITION_REACQUIRE_TOLERANCE = 0.18
HEADING_TOLERANCE = math.radians(8)
NANOSECONDS = 1_000_000_000


@dataclass(frozen=True)
class Waypoint:
    name: str
    x: float
    y: float
    yaw: float | None

    @property
    def xy(self):
        return self.x, self.y


def angle_difference(target, source):
    return math.atan2(math.sin(target - source), math.cos(target - source))


def clearance_function():
    world = ET.parse(WORLD).getroot().find("world")
    if world.attrib["name"] != "stereo_lab":
        raise ValueError("默认场景的名称已改变，请重新核对路线")
    shapes = []
    for collision in world.findall("./model/link/collision"):
        geometry = collision.find("geometry")
        box = geometry.find("box/size")
        cylinder = geometry.find("cylinder/radius")
        if box is None and cylinder is None:
            continue
        model = next(model for model in world.findall("model")
                     if collision in model.findall("./link/collision"))
        if model.find("pose") is not None or any(link.find("pose") is not None for link in model.findall("link")):
            raise ValueError("场景增加了模型或连杆位姿，请重新核对路线坐标")
        x, y, _, _, _, yaw = map(float, collision.findtext("pose", "0 0 0 0 0 0").split())
        if box is not None:
            width, depth, _ = map(float, box.text.split())
            shapes.append((x, y, yaw, width / 2, depth / 2))
        else:
            shapes.append((x, y, yaw, float(cylinder.text), None))

    def clearance(x, y):
        distances = []
        for ox, oy, yaw, a, b in shapes:
            dx, dy = x - ox, y - oy
            if b is None:
                distances.append(math.hypot(dx, dy) - a)
            else:
                c, s = math.cos(yaw), math.sin(yaw)
                distances.append(math.hypot(max(0, abs(c * dx + s * dy) - a),
                                            max(0, abs(-s * dx + c * dy) - b)))
        return min(distances)

    return clearance


def load_route(path, limit):
    data = json.loads(path.read_text())
    if data.get("world") != "stereo_lab" or data.get("robot") != "stereo_robot":
        raise ValueError("路线只支持 stereo_lab 场景中的 stereo_robot")
    entries = data["waypoints"]
    if not entries or (limit is not None and not 1 <= limit <= len(entries)):
        raise ValueError("航点为空，或 --limit 超出航点数量")
    result = []
    for item in entries[:limit]:
        name, x, y = item["name"], float(item["x"]), float(item["y"])
        if not (math.isfinite(x) and math.isfinite(y)):
            raise ValueError(f"{name} 的位置无效")
        yaw = None
        if item.get("observe", True):
            if ("look_at" in item) == ("yaw_deg" in item):
                raise ValueError(f"{name} 应指定 look_at 或 yaw_deg")
            if "look_at" in item:
                tx, ty = map(float, item["look_at"])
                if not (math.isfinite(tx) and math.isfinite(ty)) or (x, y) == (tx, ty):
                    raise ValueError(f"{name} 的观察目标无效")
                yaw = math.atan2(ty - y, tx - x)
            else:
                yaw = math.radians(float(item["yaw_deg"]))
            if not math.isfinite(yaw):
                raise ValueError(f"{name} 的观察角度无效")
        result.append(Waypoint(name, x, y, yaw))
    return result


def validate_route(route, clearance):
    previous = (0.0, 0.0)
    length, minimum = 0.0, math.inf
    for point in route:
        distance = math.dist(previous, point.xy)
        steps = max(1, math.ceil(distance / 0.025))
        for i in range(steps + 1):
            x = previous[0] + (point.x - previous[0]) * i / steps
            y = previous[1] + (point.y - previous[1]) * i / steps
            if max(abs(x), abs(y)) >= 4.925:
                raise ValueError(f"通往 {point.name} 的线段离开了房间")
            gap = clearance(x, y)
            if gap < ROUTE_CLEARANCE:
                raise ValueError(f"通往 {point.name} 的线段距离碰撞面仅 {gap:.2f} m")
            minimum = min(minimum, gap)
        length += distance
        previous = point.xy
    return length, minimum


def stamp_ns(stamp):
    return stamp.sec * NANOSECONDS + stamp.nanosec


def steering(x, y, yaw, point, speed, turn, position_reached):
    distance = math.hypot(point.x - x, point.y - y)
    # Skid-steer turns can move the base slightly after it reaches a waypoint.
    tolerance = POSITION_REACQUIRE_TOLERANCE if position_reached else POSITION_TOLERANCE
    if distance > tolerance:
        error = angle_difference(math.atan2(point.y - y, point.x - x), yaw)
        forward = min(speed, 0.75 * distance) if abs(error) < 0.30 else 0.0
        return forward, max(-turn, min(turn, 1.8 * error)), False, False
    if point.yaw is not None:
        error = angle_difference(point.yaw, yaw)
        if abs(error) > HEADING_TOLERANCE:
            return 0.0, max(-turn, min(turn, 1.5 * error)), True, False
    return 0.0, 0.0, True, True


class Pilot:
    def __init__(self, node):
        from geometry_msgs.msg import Twist
        from nav_msgs.msg import OccupancyGrid, Path as PathMessage
        from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
        from rosgraph_msgs.msg import Clock
        from sensor_msgs.msg import PointCloud2
        from std_msgs.msg import UInt8

        self.twist = Twist
        self.clock = None
        self.last_clock = time.monotonic()
        self.truth = None
        self.has_map = False
        self.status = None
        self.depth = deque(maxlen=512)
        self.matched = set()
        self.clock_reset = False
        durable = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.publisher = node.create_publisher(Twist, "/cmd_vel", 1)
        node.create_subscription(Clock, "/clock", self.on_clock, qos_profile_sensor_data)
        node.create_subscription(OccupancyGrid, "/map", self.on_map, durable)
        node.create_subscription(UInt8, "/visual_slam/status", self.on_status, durable)
        node.create_subscription(PointCloud2, "/stereo/depth/filtered_points", self.on_depth, qos_profile_sensor_data)
        node.create_subscription(PathMessage, "/visual_slam/path", self.on_path, durable)

    def on_clock(self, message):
        current = stamp_ns(message.clock)
        if self.clock is not None and current < self.clock:
            self.clock_reset = True
        if self.clock != current:
            self.clock = current
            self.last_clock = time.monotonic()

    def on_pose(self, message):
        for pose in message.pose:
            if pose.name != "stereo_robot":
                continue
            t, q = pose.position, pose.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            if all(math.isfinite(v) for v in (t.x, t.y, yaw)):
                # The transport callback runs on its own thread.
                self.truth = time.monotonic(), (t.x, t.y, yaw)
            return

    def on_map(self, message):
        self.has_map = any(cell >= 0 for cell in message.data)

    def on_status(self, message):
        self.status = message.data

    def on_depth(self, message):
        if message.width and message.height:
            stamp = stamp_ns(message.header.stamp)
            if not self.depth or self.depth[-1] != stamp:
                self.depth.append(stamp)

    def on_path(self, message):
        if message.header.frame_id != "map" or not self.depth:
            return
        seen = set(self.depth)
        self.matched = {stamp for pose in message.poses
                        if (stamp := stamp_ns(pose.header.stamp)) in seen}

    def send(self, forward=0.0, turn=0.0):
        command = self.twist()
        command.linear.x = forward
        command.angular.z = turn
        self.publisher.publish(command)


def stop_process(process, timeout):
    if process is None or process.poll() is not None:
        return
    for action, duration in ((signal.SIGINT, timeout), (signal.SIGTERM, 5)):
        try:
            os.killpg(process.pid, action)
            process.wait(timeout=duration)
            return
        except ProcessLookupError:
            return
        except subprocess.TimeoutExpired:
            pass
    os.killpg(process.pid, signal.SIGKILL)
    process.wait()


def drive(rclpy, node, pilot, route, args, sim, clearance, log):
    log.writerow(("index", "waypoint", "sim_seconds", "x", "y", "yaw_rad", "new_depth_frames"))
    index, last_tick = 0, None
    segment_start, settled_at = None, None
    position_reached = False
    lost_at = None
    start_wall = time.monotonic()
    ready = False
    while index < len(route):
        rclpy.spin_once(node, timeout_sec=0.10)
        if sim.poll() is not None:
            raise RuntimeError("仿真提前退出，请查看日志")
        if pilot.clock_reset:
            raise RuntimeError("仿真时间已重置，请重新启动路线")
        now = time.monotonic()
        truth = pilot.truth
        fresh = truth is not None and now - pilot.last_clock < 5 and now - truth[0] < 5
        if not ready:
            ready = bool(fresh and pilot.clock is not None and pilot.status == 1 and pilot.matched)
            if not ready:
                if now - start_wall > args.startup_timeout:
                    raise RuntimeError(f"初始化超时：clock={pilot.clock}，真值位姿={truth}，"
                                       f"SLAM 状态={pilot.status}，匹配深度={len(pilot.matched)}")
                continue
            print("传感器、SLAM 与真值位姿已就绪，开始路线。", flush=True)
        if not fresh or pilot.status != 1:
            pilot.send()
            settled_at = None
            if lost_at is None:
                lost_at = now
                print("暂停：等待仿真时钟、真值位姿和 SLAM 跟踪恢复。", flush=True)
            if now - lost_at > 60:
                raise RuntimeError("连续 60 秒未恢复有效跟踪或仿真数据")
            continue
        lost_at = None
        stamp = pilot.clock
        if last_tick is not None and stamp - last_tick < 50_000_000:
            continue
        last_tick = stamp
        x, y, yaw = truth[1]
        point = route[index]
        if clearance(x, y) < STOP_CLEARANCE or max(abs(x), abs(y)) >= 4.925:
            raise RuntimeError(f"离场景碰撞面过近，已停车，当前真值 ({x:.2f}, {y:.2f})")
        if segment_start is None:
            segment_start = stamp
            segment_budget = 30 + 3 * math.dist((x, y), point.xy) / args.speed
            print(f"[{index + 1}/{len(route)}] {point.name} → ({point.x:.2f}, {point.y:.2f})", flush=True)
        forward, turn, position_reached, reached = steering(
            x, y, yaw, point, args.speed, args.turn, position_reached)
        if (stamp - segment_start) / NANOSECONDS > segment_budget:
            stage = "等待深度" if reached else ("调整朝向" if position_reached else "接近航点")
            distance = math.dist((x, y), point.xy)
            raise RuntimeError(f"航点超时：{point.name}，阶段={stage}，距目标 {distance:.2f} m，"
                               f"当前真值 ({x:.2f}, {y:.2f})")
        pilot.send(forward, turn)
        if not reached:
            settled_at = None
            continue
        if settled_at is None:
            settled_at = stamp
        matched = sum(value >= settled_at + 250_000_000 for value in pilot.matched)
        if point.yaw is not None and stamp - settled_at > 10 * NANOSECONDS and matched < 2:
            raise RuntimeError(f"{point.name} 的新深度无法与 SLAM 位姿配对")
        if point.yaw is None or (stamp - settled_at >= 450_000_000 and matched >= 2):
            log.writerow((index + 1, point.name, stamp / NANOSECONDS, x, y, yaw, matched))
            index += 1
            # Consecutive views at the same position only need a new heading.
            position_reached = index < len(route) and route[index].xy == point.xy
            segment_start = settled_at = None
    pilot.send()


def save_grid(directory, env):
    command = [
        "ros2", "run", "nav2_map_server", "map_saver_cli",
        "-f", str(directory / "map"), "--fmt", "pgm", "--ros-args",
        "-p", "use_sim_time:=true", "-p", "map_subscribe_transient_local:=true",
        "-p", "save_map_timeout:=8.0",
    ]
    with (directory / "map_saver.log").open("w") as log:
        process = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT,
                                   cwd=PROJECT, env=env, start_new_session=True)
        try:
            return (process.wait(timeout=20) == 0 and (directory / "map.yaml").is_file()
                    and (directory / "map.pgm").is_file())
        except subprocess.TimeoutExpired:
            return False
        finally:
            stop_process(process, 3)


def run_auto(args, route, clearance):
    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.transport13 import Node as GazeboNode
    from rclpy.signals import SignalHandlerOptions
    import rclpy

    args.output.mkdir(parents=True, exist_ok=True)
    if shutil.disk_usage(args.output).free < 2 * 1024**3:
        raise RuntimeError("自动建图需要至少 2 GiB 空闲空间")
    prefix = datetime.now().strftime("%Y%m%d-%H%M%S-")
    directory = Path(tempfile.mkdtemp(prefix=prefix, dir=args.output))
    output = directory / "output"
    log_dir = directory / "ros"
    log_dir.mkdir()
    env = {
        "ROS_DOMAIN_ID": str(160 + os.getpid() % 45),
        "ROS_LOCALHOST_ONLY": "1",
        "GZ_PARTITION": f"ch13-mapping-route-{directory.name}",
        "ROS_LOG_DIR": str(log_dir),
        "LIBGL_ALWAYS_SOFTWARE": "1",
        "QT_QPA_PLATFORM": "xcb",
        "OPENBLAS_NUM_THREADS": "1",
        "OMP_NUM_THREADS": "1",
        "OPENCV_FOR_THREADS_NUM": "1",
    }
    # Apply isolation before the local controller initializes DDS.
    os.environ.update(env)
    env = os.environ.copy()
    shutil.copyfile(args.route, directory / "route.json")
    print(f"本次结果：{directory}\n建图深度模式：{args.depth_mode}\n等待 Gazebo 和双目 SLAM 初始化，Ctrl+C 可保存已扫区域。", flush=True)
    launch = [
        "ros2", "launch", "myslam", "gazebo_nav2.launch.py",
        f"world:={WORLD}", "use_nav2:=false", f"use_rviz:={str(not args.no_rviz).lower()}",
        f"gazebo_gui:={str(args.gazebo_gui).lower()}", f"output_dir:={output}",
        f"dense_map_path:={output / 'dense_map.ply'}", f"mapping_depth_mode:={args.depth_mode}",
    ]
    status = "failed"
    sim = node = pilot = truth_node = None
    grid_saved = False
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    try:
        node = rclpy.create_node("stereo_lab_mapping_route")
        pilot = Pilot(node)
        truth_node = GazeboNode()
        truth_node.subscribe(Pose_V, TRUTH_POSE_TOPIC, pilot.on_pose)
        with (directory / "console.log").open("w") as console, \
                (directory / "waypoints.csv").open("w", newline="", buffering=1) as progress:
            sim = subprocess.Popen(launch, stdout=console, stderr=subprocess.STDOUT,
                                   cwd=PROJECT, env=env, start_new_session=True)
            drive(rclpy, node, pilot, route, args, sim, clearance, csv.writer(progress))
        status = "complete"
    except KeyboardInterrupt:
        status = "interrupted"
        print("已请求停止，正在让仿真保存当前地图。", flush=True)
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
            if truth_node is not None:
                truth_node.unsubscribe(TRUTH_POSE_TOPIC)
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()
        cloud = output / "dense_map.ply"
        if status == "complete" and (not cloud.is_file() or not grid_saved):
            status = "failed"
        (directory / "status.json").write_text(json.dumps({
            "status": status, "requested_waypoints": len(route), "depth_mode": args.depth_mode,
            "dense_map": str(cloud) if cloud.is_file() else None,
            "occupancy_map": str(directory / "map.yaml") if grid_saved else None,
        }, ensure_ascii=False, indent=2) + "\n")
        print(f"航点记录：{directory / 'waypoints.csv'}", flush=True)
        if grid_saved:
            print(f"二维地图：{directory / 'map.yaml'}", flush=True)
        elif (directory / "map_saver.log").is_file():
            print(f"二维地图未保存，请检查：{directory / 'map_saver.log'}", flush=True)
        if cloud.is_file():
            print(f"稠密点云：{cloud}\n查看：meshlab '{cloud}'", flush=True)
        else:
            print(f"尚未写出点云，请检查：{directory / 'console.log'}", flush=True)
    return {"complete": 0, "interrupted": 130, "failed": 1}[status]


def main():
    parser = argparse.ArgumentParser(description="按预设路线在 stereo_lab 建图，默认只开 RViz")
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument("--manual", action="store_true", help="用现有键盘建图流程手动驾驶")
    modes.add_argument("--check", action="store_true", help="只校验航点和碰撞间距")
    parser.add_argument("--route", type=Path, default=DEFAULT_ROUTE, help="航点 JSON")
    parser.add_argument("--limit", type=int, help="只跑前 N 个航点，适合验收")
    parser.add_argument("--gazebo-gui", action="store_true", help="自动模式也打开 Gazebo 窗口")
    parser.add_argument("--no-rviz", action="store_true", help="自动模式不打开 RViz")
    parser.add_argument("--speed", type=float, default=0.20, help="最大直行速度，单位 m/s")
    parser.add_argument("--turn", type=float, default=0.40, help="最大转速，单位 rad/s")
    parser.add_argument("--startup-timeout", type=float, default=150, help="初始化墙钟超时，单位秒")
    parser.add_argument("--output", type=Path, default=PROJECT / "results/mapping-route")
    add_depth_mode_argument(parser)
    args = parser.parse_args()
    if not (0.04 <= args.speed <= 0.28 and 0.10 <= args.turn <= 0.60 and
            math.isfinite(args.startup_timeout) and args.startup_timeout > 0):
        parser.error("直行速度范围为 0.04–0.28 m/s，转速范围为 0.10–0.60 rad/s，超时必须为正")
    try:
        args.depth_mode = resolve_depth_mode(PROJECT, args.depth_mode)
        if args.manual:
            command = PROJECT / "run.sh"
            os.execv(command, [str(command), "sim", "--mapping", "--dense", "--software-rendering",
                               "--depth-mode", args.depth_mode])
        clearance = clearance_function()
        route = load_route(args.route.expanduser(), args.limit)
        length, minimum = validate_route(route, clearance)
        print(f"路线：{len(route)} 个航点，折线 {length:.1f} m，距静态碰撞面至少约 {minimum:.2f} m", flush=True)
        if args.check:
            print(f"建图深度模式：{args.depth_mode}")
            for index, point in enumerate(route, 1):
                print(f"{index:02} {point.name} ({point.x:.2f}, {point.y:.2f})")
            return 0
        if (not args.no_rviz or args.gazebo_gui) and not os.getenv("DISPLAY"):
            parser.error("没有 X11 显示，请加 --no-rviz 并省略 --gazebo-gui")
        if not shutil.which("ros2"):
            parser.error("需要已安装的 ROS 2 Humble 环境")
        args.route = args.route.expanduser().resolve()
        args.output = args.output.expanduser().resolve()
        return run_auto(args, route, clearance)
    except (ValueError, KeyError, OSError, RuntimeError, ImportError) as exc:
        parser.exit(1, f"路线停止：{exc}\n")


if __name__ == "__main__":
    raise SystemExit(main())
