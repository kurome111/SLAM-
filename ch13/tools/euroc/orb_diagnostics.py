"""Compare poses at tracking time with the final ORB-SLAM3 EuRoC export."""
import csv
import html

import numpy as np

from euroc import analyze_euroc as analyze, orb_slam3


ALERT_STEP_M = 0.25
MAX_FRAME_GAP_S = 0.12
STATE_NAMES = {-1: "SYSTEM_NOT_READY", 0: "NO_IMAGES_YET", 1: "NOT_INITIALIZED",
               2: "OK", 3: "RECENTLY_LOST", 4: "LOST", 5: "OK_KLT"}


def read_rows(path):
    if not path.is_file():
        return []
    with path.open() as stream:
        return [row for row in csv.DictReader(stream) if None not in row and None not in row.values()]


def position(row, prefix=""):
    return np.array([float(row[prefix + axis]) for axis in ("x", "y", "z")])


def comparable_steps(positions, times):
    steps = np.linalg.norm(np.diff(positions, axis=0), axis=1)
    steps[np.diff(times) > MAX_FRAME_GAP_S] = np.nan
    return steps


def summary_rows(times, raw_steps, final_steps, truth_steps, tracking, updates):
    rows = []
    for i, (raw, final, truth) in enumerate(zip(raw_steps, final_steps, truth_steps), start=1):
        if not (raw >= ALERT_STEP_M or final >= ALERT_STEP_M):
            continue
        sample = tracking[i]
        wall_time = float(sample["elapsed_s"]) if sample else None
        if raw >= ALERT_STEP_M:
            evidence = "跟踪输出已有跳变"
        elif np.isfinite(raw):
            evidence = "仅最终轨迹出现大跳变"
        else:
            evidence = "最终轨迹跳变，缺同帧跟踪数据"
        nearby = [event for event in updates
                  if abs(event["t"] - times[i]) < 0.000002 or
                  (sample and event["id"] == sample["ref_kf_id"])]
        after = [event for event in nearby if wall_time is not None and event["wall"] >= wall_time]
        largest = max(after, key=lambda event: event["step"], default=None)
        rows.append({
            "frame_s": times[i], "previous_frame_s": times[i - 1],
            "tracked_step_m": raw, "final_step_m": final, "reference_step_m": truth,
            "state": STATE_NAMES.get(int(sample["state"]), sample["state"]) if sample else "",
            "map_inliers": sample["map_inliers"] if sample else "",
            "reference_kf_id": sample["ref_kf_id"] if sample else "",
            "evidence": evidence,
            "later_kf_phase": largest["phase"] if largest else "",
            "later_kf_step_m": largest["step"] if largest else None,
            "later_kf_id": largest["id"] if largest else "",
        })
    return rows


def write_plot(out, times, raw_steps, final_steps, truth_steps, tracking, updates):
    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(3, 1, figsize=(11, 7.5), sharex=True, layout="constrained")
    try:
        for data, name in ((raw_steps, "Online tracking"), (final_steps, "Final export"),
                           (truth_steps, "EuRoC reference")):
            if np.isfinite(data).any():
                axes[0].plot(times[1:], data, label=name)
        axes[0].axhline(ALERT_STEP_M, color="gray", linestyle="--", label="Candidate threshold")
        axes[0].set_ylabel("Frame step (m)")
        axes[0].legend(loc="upper right")
        if any(tracking):
            for key, label in (("features", "Detected features"), ("map_inliers", "Non-outlier map matches")):
                axes[1].plot(times, [float(row[key]) if row else np.nan for row in tracking], label=label)
            axes[1].legend(loc="upper right")
        axes[1].set_ylabel("Features / matches")
        for phase in sorted({event["phase"] for event in updates}):
            events = [event for event in updates
                      if event["phase"] == phase and event["step"] >= 0.005]
            if events:
                axes[2].scatter([e["t"] for e in events], [e["step"] for e in events], s=8, label=phase)
        if axes[2].collections:
            axes[2].legend(loc="upper right", fontsize=7, ncol=2)
        axes[2].set(xlabel="Time since first input image (s)", ylabel="Keyframe update (m)")
        for ax in axes:
            ax.grid(True, alpha=0.25)
        fig.savefig(out / "orb_diagnostics.png", dpi=135)
    finally:
        plt.close(fig)


def write(out, dataset, mode):
    raw_path = out / "orb_tracking.csv"
    update_path = out / "orb_keyframe_updates.csv"
    final_path = out / "CameraTrajectory.txt"
    if not raw_path.is_file() and not final_path.is_file():
        return None
    stamps = np.asarray([int(s) for s in (out / "input_timestamps.txt").read_text().splitlines()
                         if s.strip()], dtype=np.int64)
    if len(stamps) < 2:
        return None
    times = (stamps - stamps[0]) * 1e-9
    # Match the trajectory export's existing microsecond precision.
    keys = np.rint(stamps.astype(np.float64) / 1000).astype(np.int64)
    index = {int(key): i for i, key in enumerate(keys)}
    tracking = [None] * len(stamps)
    raw_xyz, final_xyz, truth_xyz = (np.full((len(stamps), 3), np.nan) for _ in range(3))
    to_body = orb_slam3.left_rectified_from_body(dataset, out / "EuRoC.yaml") if mode == "stereo" else None
    for row in read_rows(raw_path):
        i = index.get(round(float(row["stamp_s"]) * 1e6))
        if i is None:
            continue
        tracking[i] = row
        if row["pose_valid"] == "1":
            p = position(row)
            q = np.array([float(row[key]) for key in ("qx", "qy", "qz", "qw")])
            if np.isfinite(p).all() and np.isfinite(q).all() and np.linalg.norm(q) > 0:
                if to_body is not None:
                    rectified = analyze.evaluation.make_pose(p, analyze.evaluation.quaternion_to_rotation(*q))
                    p = (rectified @ to_body)[:3, 3]
                raw_xyz[i] = p
    final_error = None
    if final_path.is_file() and final_path.stat().st_size:
        try:
            final_keys, poses = orb_slam3.load_trajectory(final_path, "ns")
        except (OSError, ValueError) as exc:
            final_error = f"最终轨迹读取失败。{exc}"
        else:
            if to_body is not None:
                poses = poses @ to_body
            for stamp, pose in zip(final_keys, poses):
                i = index.get(int(stamp))
                if i is not None:
                    final_xyz[i] = pose[:3, 3]
    ts, truth = analyze.evaluation.read_euroc_groundtruth(
        dataset / "mav0/state_groundtruth_estimate0/data.csv", np.eye(4))
    for i, j in analyze.evaluation.associate(keys * 1e-6, ts, 0.01):
        truth_xyz[i] = truth[j, :3, 3]
    events = [{"t": float(row["kf_stamp_s"]) - stamps[0] * 1e-9,
               "wall": float(row["elapsed_s"]), "id": row["kf_id"], "phase": row["phase"],
               "step": float(np.linalg.norm(position(row, "after_") - position(row, "before_")))}
              for row in read_rows(update_path)]
    raw, final, reference = (comparable_steps(p, times) for p in (raw_xyz, final_xyz, truth_xyz))
    rows = summary_rows(times, raw, final, reference, tracking, events)
    fields = ("frame_s", "previous_frame_s", "tracked_step_m", "final_step_m", "reference_step_m",
              "state", "map_inliers", "reference_kf_id", "evidence", "later_kf_phase",
              "later_kf_step_m", "later_kf_id")
    with (out / "orb_pose_anomalies.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerows({k: "" if isinstance(v, float) and not np.isfinite(v) else v
                          for k, v in row.items()} for row in rows)
    write_plot(out, times, raw, final, reference, tracking, events)
    links = [("orb_pose_anomalies.csv", "跳变候选 CSV"), ("orb_tracking.csv", "逐帧跟踪 CSV"),
             ("orb_keyframe_updates.csv", "关键帧优化 CSV"), ("console.log", "运行日志")]
    content = [
        "<!doctype html><html lang='zh-CN'><meta charset='utf-8'><title>ORB 位姿诊断</title>",
        "<style>body{font:16px system-ui;margin:32px}img{max-width:100%}td,th{padding:5px;"
        "border-bottom:1px solid #ddd}table{border-collapse:collapse}</style>",
        f"<h1>{html.escape(dataset.name)} · {html.escape(mode)} · ORB 位姿诊断</h1>",
        "<p>" + " · ".join(f"<a href='{file}'>{label}</a>" for file, label in links if (out / file).is_file()) + "</p>",
        f"<p>跟踪记录 {sum(row is not None for row in tracking)} 帧，关键帧优化记录 {len(events)} 条。"
        f"候选条件为相邻输入帧位移至少 {ALERT_STEP_M:g} m。"
        "曲线横轴按输入时间对齐，优化散点使用被更新的关键帧时间。CSV 的 elapsed_s 记录实际执行顺序。</p>",
        "<p>跟踪和最终导出只在同一对图像上计算位移大小。优化记录显示同帧或参考关键帧在跟踪之后的最大一次更新。"
        "候选和时间先后用于缩小排查范围，正常回环也可能改动位姿。</p>",
        "<img src='orb_diagnostics.png' alt='逐帧位移、特征和关键帧更新对照'>",
        "<table><tr><th>图像时间 s</th><th>跟踪 m</th><th>最终 m</th><th>真值 m</th>"
        "<th>状态</th><th>地图匹配</th><th>证据</th><th>相关的后续更新</th></tr>",
    ]
    if not any(tracking):
        content.insert(4, "<p>没有可匹配的逐帧跟踪记录。图中的位移来自已有最终轨迹和参考数据。</p>")
    if final_error:
        content.insert(4, f"<p>{html.escape(final_error)}</p>")

    def show(value):
        if value is None or (isinstance(value, float) and not np.isfinite(value)):
            return "—"
        return html.escape(f"{value:.3f}" if isinstance(value, float) else str(value))
    ranked = sorted(rows, key=lambda row: max(v for v in (row["tracked_step_m"], row["final_step_m"])
                                               if np.isfinite(v)), reverse=True)
    for row in ranked[:30]:
        values = [row[key] for key in ("frame_s", "tracked_step_m", "final_step_m", "reference_step_m",
                                       "state", "map_inliers", "evidence")]
        later = f'{row["later_kf_phase"]} · {show(row["later_kf_step_m"])} m' if row["later_kf_phase"] else "—"
        content.append("<tr>" + "".join(f"<td>{show(v)}</td>" for v in [*values, later]) + "</tr>")
    if not rows:
        content.append("<tr><td colspan='8'>当前数据未触发候选阈值。</td></tr>")
    path = out / "orb_diagnostics.html"
    path.write_text("\n".join([*content, "</table></html>"]) + "\n", encoding="utf-8")
    return path
