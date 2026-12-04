#!/usr/bin/env python3
"""Summarize mapping logs; optionally monitor live ROS diagnostic topics.

No NumPy/OpenCV dependency. This tool never publishes commands or changes maps.
"""
import argparse
import json
import math
from pathlib import Path
import re
import sys
import time


def fields(text):
    return dict(re.findall(r"([A-Za-z_]+)=([^\s,]+)", text))


def number(values, key, default=0.0):
    try:
        return float(values.get(key, default))
    except (ValueError, TypeError):
        return default


class Report:
    def __init__(self):
        self.backend = "myslam"
        self.loops = 0
        self.graph_runs = 0
        self.ba_runs = 0
        self.rebuilds = 0
        self.status = None
        self.optimization = {}
        self.mapping = {}
        self.last_rebuild = {}
        self.depth = {}

    def feed(self, line):
        if "vins_fusion_node" in line or "VINS map aligned" in line:
            self.backend = "vins_fusion"
        if "VINS loop accepted:" in line:
            self.loops += 1
        if "VINS pose graph optimized" in line:
            self.graph_runs += 1
        if "Loop accepted:" in line:
            self.loops += 1
        if "Global pose graph optimized" in line:
            self.graph_runs += 1
        if "Global BA finished" in line and "rejected_loop_regression" not in line:
            self.ba_runs += 1
        if "Rebuilt occupancy map from" in line:
            self.rebuilds += 1
        if "Optimization diagnostics:" in line:
            self.optimization = fields(line.split("Optimization diagnostics:", 1)[1])
        if "Mapping diagnostics:" in line:
            self.set_mapping(fields(line.split("Mapping diagnostics:", 1)[1]))
        if "Depth filter:" in line:
            self.depth.update(fields(line.split("Depth filter:", 1)[1]))
        match = re.search(r"Frontend status -?\d+ -> (\d+)", line)
        if match:
            self.status = int(match.group(1))

    def set_mapping(self, values):
        self.mapping = values
        if number(values, "rebuilt"):
            self.last_rebuild = dict(values)

    def findings(self):
        result = []
        m, d, o = self.mapping, self.depth, self.optimization
        if self.status == 3:
            result.append("跟踪已丢失：当前图像可能没有可用于建图的新位姿。")
        if number(m, "path_age_wall_s", -1) < 0 and m:
            result.append("尚未收到有效 map 坐标系轨迹，检查 SLAM 初始化和 /visual_slam/path。")
        elif number(m, "path_age_wall_s") > 3:
            result.append("优化轨迹超过 3 秒未更新，检查 SLAM 是否忙于优化或节点是否中断。")
        if number(m, "missing_poses"):
            result.append("部分历史深度没有对应时刻的位姿；检查完整历史轨迹、时间戳和跟踪状态。")
        pending = number(m, "waiting_for_pose")
        if pending:
            if (pending >= 60 or number(m, "dropped_pending") or
                    number(m, "path_age_wall_s") > 3 or self.status == 3):
                result.append("深度仍在等待对应时刻的位姿；结合等待队列丢弃、轨迹更新和估计状态检查是否持续积压。")
            else:
                result.append("近期深度正在等待对应位姿；少量尾部等待通常来自估计和轨迹发布延迟，不能据此判断跟踪故障。")
        if number(m, "dropped_pending"):
            result.append("等待位姿的队列曾溢出并丢帧；这与原始点云归档、历史总容量是不同计数。")
        # Old versions used one counter for both pending-queue overflow and
        # rejecting all new scans once the default 2,000-scan limit was reached.
        # The new storage budget bounds resident point clouds, not total history.
        if ("resident_scans" not in m and "archived_scans" not in m and
                "new_scans" in m and number(m, "stored") >= 2000 and
                number(m, "dropped") > 0 and number(m, "new_scans") == 0):
            result.append("旧版日志可能已耗尽历史容量：达到 2000 份后没有新增观测且丢弃计数增加；该版本可能拒收后续建图数据。")
        if m.get("reason") == "unchanged":
            result.append("本次无需重构：没有新增保留观测，也没有超过阈值的历史位姿改动。")
        if o.get("ba") == "keyframe_limit":
            result.append("最近一次回环跳过全局 BA：超过关键帧上限；位姿图仍执行了。")
        if o.get("ba") == "rejected_loop_regression":
            result.append("全局 BA 候选解破坏回环一致性，已拒绝写回；保留位姿图校正结果。")
        if o:
            if number(o, "cost_after") > number(o, "cost_before") + 1e-6:
                result.append("位姿图目标值升高，检查该次回环约束和优化结果。")
            if (number(o, "loop_translation_final_m") > number(o, "loop_translation_graph_m") + .05 or
                    number(o, "loop_rotation_final_rad") > number(o, "loop_rotation_graph_rad") + .02):
                result.append("全局 BA 后回环残差增大，需要检查稀疏观测与回环约束是否冲突。")
        raw = number(d, "raw")
        if raw and number(d, "uncertainty_rejected") / raw > .3:
            result.append("超过 30% 候选深度被距离误差筛选剔除，远墙可能因此缺失。")
        if raw and number(d, "consistency_rejected") / raw > .3:
            result.append("超过 30% 候选深度未通过一致性筛选；需检查双目图像和遮挡边界。")
        if d.get("odom_tf") == "0":
            result.append("图像时刻缺少 odom TF：实时障碍点云未发布；历史地图另依赖轨迹。")
        if not o and self.backend != "vins_fusion":
            result.append("还没有新格式的全局优化诊断；旧日志或尚未触发回环时无法判定位姿改变量。")
        return result

    def render(self):
        status = {0: "初始化", 1: "跟踪良好（不等于位姿准确）", 2: "跟踪较弱", 3: "跟踪丢失"}
        lines = ["SLAM / 地图诊断", f"跟踪：{status.get(self.status, '尚未收到状态')}",
                 f"日志累计：接受回环 {self.loops} 次；位姿图 {self.graph_runs} 次；全局 BA {self.ba_runs} 次；地图重构 {self.rebuilds} 次"]
        if self.backend == "vins_fusion":
            lines[0] = "SLAM / 地图诊断（官方 VINS-Fusion：双目 + IMU）"
            lines[1] = f"估计状态：{self.status}（1=持续收到估计，3=估计超时；不代表精度）"
            lines[2] = f"日志累计：接受回环 {self.loops} 次；位姿图 {self.graph_runs} 次；地图重构 {self.rebuilds} 次"
        o, m, d = self.optimization, self.mapping, self.depth
        if o:
            lines += [f"最近全局优化：事件 {o.get('event')}，关键帧 {o.get('keyframes')}，BA={o.get('ba')}",
                      f"  加权目标值 {o.get('cost_before')} → {o.get('cost_after')}；总耗时 {o.get('elapsed_ms')} ms",
                      f"  最终最大位姿改动：{number(o, 'final_max_translation_m'):.3f} m / {math.degrees(number(o, 'final_max_rotation_rad')):.2f}°",
                      "  回环平移残差 RMSE（优化前→位姿图后→BA后/最终）："
                      f"{number(o, 'loop_translation_before_m'):.3f} → {number(o, 'loop_translation_graph_m'):.3f} → {number(o, 'loop_translation_final_m'):.3f} m",
                      "  回环旋转残差 RMSE："
                      f"{math.degrees(number(o, 'loop_rotation_before_rad')):.2f} → {math.degrees(number(o, 'loop_rotation_graph_rad')):.2f} → {math.degrees(number(o, 'loop_rotation_final_rad')):.2f}°"]
        if m:
            lines += [f"地图当前：{m.get('reason')}；历史观测 {m.get('stored')}，等位姿 {m.get('waiting_for_pose')}，缺历史位姿 {m.get('missing_poses')}"]
            if "resident_scans" in m or "archived_scans" in m:
                lines.append(f"  历史存储：驻内存 {m.get('resident_scans', '未记录')} 份，"
                             f"已归档 {m.get('archived_scans', '未记录')} 份；"
                             f"归档 {number(m, 'archive_bytes') / (1024 * 1024):.2f} MiB"
                             f"（{m.get('archive_bytes', '未记录')} 字节）")
            if "dropped_pending" in m:
                lines.append(f"  等待队列累计丢弃 {m['dropped_pending']} 份（单独计数，不含历史归档）。")
            elif "dropped" in m:
                lines.append(f"  旧版丢弃计数 {m['dropped']} 份（旧日志未区分等待队列溢出与历史容量拒收）。")
            if any(key in m for key in ("projected_scans", "replayed_scans", "replayed_votes")):
                lines.append(f"  本次计算：重新投影 {m.get('projected_scans', '未记录')} 份；"
                             f"顺序回放 {m.get('replayed_scans', '未记录')} 份 / "
                             f"{m.get('replayed_votes', '未记录')} 格票。")
            if "incremental" in m:
                mode = ("增量追加" if number(m, "incremental") else
                        "历史顺序重放" if number(m, "rebuilt") else "无网格更新")
                lines.append(f"  更新方式：{mode}。")
            if "update_ms" in m:
                rebuild = (f"网格重构 {number(m, 'rebuild_ms'):.1f} ms；"
                           if "rebuild_ms" in m else "")
                lines.append(f"  位姿与历史更新 {number(m, 'update_ms'):.1f} ms；{rebuild}"
                             f"地图更新总耗时 {number(m, 'elapsed_ms'):.1f} ms。")
            elif "elapsed_ms" in m:
                lines.append(f"  旧版重构耗时 {number(m, 'elapsed_ms'):.1f} ms（不含位姿与历史更新）。")
        if self.last_rebuild:
            r = self.last_rebuild
            lines += [f"最近重构：原因={r.get('reason')}，新增 {r.get('new_scans')}，校正历史 {r.get('corrected_scans')} 份",
                      f"  历史位姿最大改动 {number(r, 'max_translation_m'):.3f} m / {math.degrees(number(r, 'max_rotation_rad')):.2f}°；改变 {r.get('changed_cells')} 格，清除旧占据 {r.get('removed_occupied_cells')} 格"]
        if d:
            lines += [f"深度：候选 {d.get('raw')} → 接受 {d.get('accepted')}；一致性剔除 {d.get('consistency_rejected')}，距离误差剔除 {d.get('uncertainty_rejected')}",
                      f"  地面 {d.get('ground')}，障碍 {d.get('obstacles')}；有效 TF={d.get('odom_tf', '旧日志未记录')}，地面拟合={d.get('plane_fitted')}"]
            if "sensitivity_limit_m" in d:
                limit = min(number(d, 'max_depth_m'), number(d, 'sensitivity_limit_m'))
                lines.append(f"  深度上限与误差筛选共同允许约 {limit:.2f} m（不保证每处都有可靠深度）。")
        lines += ["判读提示："] + ["  • " + item for item in self.findings()]
        lines.append("这些指标不是真值精度；目标值降低不能证明墙体已对齐。")
        return "\n".join(lines)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run-dir", type=Path, help="运行目录，默认选最新 sim-*；启动后固定该目录")
    parser.add_argument("--watch", action="store_true", help="每秒刷新，Ctrl+C 退出")
    parser.add_argument("--live", action="store_true", help="订阅当前 ROS 状态和诊断话题，需 source ROS")
    args = parser.parse_args()
    if args.live and not args.watch:
        parser.error("--live 必须与 --watch 一起使用")
    root = Path(__file__).resolve().parents[1]
    runs = sorted(p for p in (root / "ros2_runtime_logs").glob("sim-*")
                  if (p / "console.log").is_file() and not (p / "launch-arguments.txt").exists())
    run = args.run_dir or (runs[-1] if runs else None)
    if run is None or not (run / "console.log").is_file():
        parser.error("没有找到 console.log；先启动仿真或指定 --run-dir")
    report = Report()
    node = rclpy = None
    received = {}
    if args.live:
        import rclpy
        from rclpy.qos import QoSProfile, DurabilityPolicy
        from std_msgs.msg import String, UInt8
        rclpy.init()
        node = rclpy.create_node("mapping_diagnostic_monitor")
        durable = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)

        def callback(message, kind):
            received[kind] = time.monotonic()
            if kind == "mapping":
                report.set_mapping(fields(message.data))
            elif kind == "depth":
                report.depth.update(fields(message.data))
            else:
                report.status = message.data

        for topic, kind, msg_type, qos in (
                ("/mapping/diagnostics", "mapping", String, durable),
                ("/stereo/depth/diagnostics", "depth", String, durable),
                ("/visual_slam/status", "status", UInt8, 10)):
            node.create_subscription(msg_type, topic,
                lambda msg, kind=kind: callback(msg, kind), qos)
    try:
        with (run / "console.log").open(errors="replace") as stream:
            while True:
                # Wait for complete records when tailing a concurrently written file.
                while True:
                    position = stream.tell()
                    line = stream.readline()
                    if not line or not line.endswith("\n"):
                        stream.seek(position)
                        break
                    report.feed(line)
                if node:
                    deadline = time.monotonic() + 1
                    while time.monotonic() < deadline and rclpy.ok():
                        rclpy.spin_once(node, timeout_sec=.1)
                if args.watch and sys.stdout.isatty():
                    print("\033[2J\033[H", end="")
                print(f"运行目录：{run}\n{report.render()}")
                if args.live:
                    for kind in ("status", "mapping", "depth"):
                        age = time.monotonic() - received.get(kind, 0)
                        if kind not in received or age > 5:
                            print(f"注意：{kind} 诊断话题未收到或已超过 5 秒未更新，显示值可能过期。")
                elif args.watch:
                    print("仅跟随日志；如需精确判断话题是否停更，使用 --live。")
                report_dir = run / "diagnostics"
                report_dir.mkdir(exist_ok=True)
                snapshot = dict(vars(report), findings=report.findings(),
                                report_wall_time=time.time(), live_topic_last_received_monotonic=received)
                temp = report_dir / "report.json.tmp"
                temp.write_text(json.dumps(snapshot, ensure_ascii=False, indent=2))
                temp.replace(report_dir / "report.json")
                if not args.watch or (node and not rclpy.ok()):
                    break
                if not node:
                    time.sleep(1)
    except KeyboardInterrupt:
        pass
    finally:
        if node:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()


if __name__ == "__main__":
    main()
