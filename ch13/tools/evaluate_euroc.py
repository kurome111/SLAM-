#!/usr/bin/env python3
"""Evaluate a TUM trajectory against EuRoC ground truth."""

import argparse
import csv
import html
import json
import math
import re
from pathlib import Path

import numpy as np


def quaternion_to_rotation(qx, qy, qz, qw):
    q = np.array([qw, qx, qy, qz], dtype=float)
    q /= np.linalg.norm(q)
    w, x, y, z = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w),
         2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z),
         2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w),
         1 - 2 * (x * x + y * y)],
    ])


def rotation_to_quaternion(rotation):
    trace = np.trace(rotation)
    if trace > 0:
        scale = math.sqrt(trace + 1.0) * 2
        qw = 0.25 * scale
        qx = (rotation[2, 1] - rotation[1, 2]) / scale
        qy = (rotation[0, 2] - rotation[2, 0]) / scale
        qz = (rotation[1, 0] - rotation[0, 1]) / scale
    else:
        index = int(np.argmax(np.diag(rotation)))
        if index == 0:
            scale = math.sqrt(1 + rotation[0, 0] - rotation[1, 1] -
                              rotation[2, 2]) * 2
            qw = (rotation[2, 1] - rotation[1, 2]) / scale
            qx = 0.25 * scale
            qy = (rotation[0, 1] + rotation[1, 0]) / scale
            qz = (rotation[0, 2] + rotation[2, 0]) / scale
        elif index == 1:
            scale = math.sqrt(1 + rotation[1, 1] - rotation[0, 0] -
                              rotation[2, 2]) * 2
            qw = (rotation[0, 2] - rotation[2, 0]) / scale
            qx = (rotation[0, 1] + rotation[1, 0]) / scale
            qy = 0.25 * scale
            qz = (rotation[1, 2] + rotation[2, 1]) / scale
        else:
            scale = math.sqrt(1 + rotation[2, 2] - rotation[0, 0] -
                              rotation[1, 1]) * 2
            qw = (rotation[1, 0] - rotation[0, 1]) / scale
            qx = (rotation[0, 2] + rotation[2, 0]) / scale
            qy = (rotation[1, 2] + rotation[2, 1]) / scale
            qz = 0.25 * scale
    return np.array([qx, qy, qz, qw])


def make_pose(translation, rotation):
    pose = np.eye(4)
    pose[:3, :3] = rotation
    pose[:3, 3] = translation
    return pose


def read_tum(path):
    timestamps, poses = [], []
    with Path(path).open(encoding="utf-8") as stream:
        for line in stream:
            line = line.strip()
            if not line or line.startswith("#"):
                continue
            values = [float(value) for value in line.split()]
            if len(values) != 8:
                raise ValueError(f"invalid TUM trajectory line: {line}")
            timestamps.append(values[0])
            poses.append(make_pose(
                np.array(values[1:4]),
                quaternion_to_rotation(*values[4:8])))
    return np.asarray(timestamps), np.asarray(poses)


def read_cam0_extrinsic(path):
    text = Path(path).read_text(encoding="utf-8")
    match = re.search(r"T_BS:\s*.*?data:\s*\[([^]]+)\]", text, re.S)
    if not match:
        raise ValueError(f"cannot find T_BS in {path}")
    values = [float(value.strip()) for value in match.group(1).split(",")]
    if len(values) != 16:
        raise ValueError(f"T_BS in {path} does not contain 16 values")
    return np.asarray(values).reshape(4, 4)


def read_euroc_groundtruth(path, body_from_camera):
    timestamps, poses = [], []
    with Path(path).open(encoding="utf-8") as stream:
        reader = csv.reader(stream)
        for row in reader:
            if not row or row[0].startswith("#"):
                continue
            values = [float(value) for value in row]
            world_from_body = make_pose(
                np.asarray(values[1:4]),
                quaternion_to_rotation(values[5], values[6], values[7],
                                       values[4]))
            timestamps.append(values[0] * 1e-9)
            poses.append(world_from_body @ body_from_camera)
    return np.asarray(timestamps), np.asarray(poses)


def associate(est_times, gt_times, max_difference):
    pairs = []
    for est_index, timestamp in enumerate(est_times):
        gt_index = int(np.searchsorted(gt_times, timestamp))
        candidates = [index for index in (gt_index - 1, gt_index)
                      if 0 <= index < len(gt_times)]
        if not candidates:
            continue
        best = min(candidates, key=lambda index: abs(gt_times[index] - timestamp))
        if abs(gt_times[best] - timestamp) <= max_difference:
            pairs.append((est_index, best))
    return pairs


def rigid_alignment(source, target):
    source_mean = source.mean(axis=0)
    target_mean = target.mean(axis=0)
    covariance = (target - target_mean).T @ (source - source_mean)
    u, _, vt = np.linalg.svd(covariance)
    correction = np.eye(3)
    if np.linalg.det(u @ vt) < 0:
        correction[2, 2] = -1
    rotation = u @ correction @ vt
    translation = target_mean - rotation @ source_mean
    return rotation, translation


def rotation_angle(rotation):
    cosine = np.clip((np.trace(rotation) - 1.0) * 0.5, -1.0, 1.0)
    return math.acos(cosine)


def statistics(values):
    values = np.asarray(values)
    return {
        "rmse": math.sqrt(float(np.mean(values ** 2))),
        "mean": float(np.mean(values)),
        "median": float(np.median(values)),
        "max": float(np.max(values)),
    }


def read_run_statistics(path):
    values = {}
    path = Path(path)
    if not path.exists():
        return values
    for line in path.read_text(encoding="utf-8").splitlines():
        if "=" not in line:
            continue
        key, value = line.split("=", 1)
        try:
            values[key] = float(value)
        except ValueError:
            values[key] = value
    return values


def evaluate(est_times, est_poses, gt_times, gt_poses, max_difference,
             rpe_delta):
    pairs = associate(est_times, gt_times, max_difference)
    if len(pairs) < 3:
        raise RuntimeError("fewer than three timestamp associations")

    est_indices = np.asarray([pair[0] for pair in pairs])
    gt_indices = np.asarray([pair[1] for pair in pairs])
    matched_est = est_poses[est_indices].copy()
    matched_gt = gt_poses[gt_indices]
    align_rotation, align_translation = rigid_alignment(
        matched_est[:, :3, 3], matched_gt[:, :3, 3])
    for pose in matched_est:
        pose[:3, :3] = align_rotation @ pose[:3, :3]
        pose[:3, 3] = align_rotation @ pose[:3, 3] + align_translation

    ate_errors = np.linalg.norm(
        matched_est[:, :3, 3] - matched_gt[:, :3, 3], axis=1)

    translation_errors, rotation_errors, rpe_times = [], [], []
    matched_times = est_times[est_indices]
    for first in range(len(matched_times)):
        target_time = matched_times[first] + rpe_delta
        second = int(np.searchsorted(matched_times, target_time))
        if second >= len(matched_times):
            break
        if abs(matched_times[second] - target_time) > max(0.1, max_difference):
            continue
        relative_est = np.linalg.inv(matched_est[first]) @ matched_est[second]
        relative_gt = np.linalg.inv(matched_gt[first]) @ matched_gt[second]
        error = np.linalg.inv(relative_gt) @ relative_est
        translation_errors.append(np.linalg.norm(error[:3, 3]))
        rotation_errors.append(math.degrees(rotation_angle(error[:3, :3])))
        rpe_times.append(matched_times[first])

    rpe_translation_stats = (
        statistics(translation_errors) if translation_errors else None)
    rpe_rotation_stats = (
        statistics(rotation_errors) if rotation_errors else None)
    details = {
        "matched_times": matched_times,
        "matched_gt": matched_gt,
        "ate_errors": np.asarray(ate_errors),
        "rpe_times": np.asarray(rpe_times),
        "rpe_translation_errors": np.asarray(translation_errors),
        "rpe_rotation_errors": np.asarray(rotation_errors),
    }
    return (pairs, matched_est, statistics(ate_errors),
            rpe_translation_stats, rpe_rotation_stats, details)


def save_aligned(path, pairs, est_times, aligned_poses):
    with Path(path).open("w", encoding="utf-8") as stream:
        for pair, pose in zip(pairs, aligned_poses):
            quaternion = rotation_to_quaternion(pose[:3, :3])
            values = [est_times[pair[0]], *pose[:3, 3], *quaternion]
            stream.write(" ".join(f"{value:.9f}" for value in values) + "\n")


def write_svg(path, title, series, x_label, y_label):
    width, height = 960, 480
    left, right, top, bottom = 76, 24, 46, 62
    all_x = np.concatenate([np.asarray(item[1]) for item in series])
    all_y = np.concatenate([np.asarray(item[2]) for item in series])
    x_min, x_max = float(np.min(all_x)), float(np.max(all_x))
    y_min, y_max = float(np.min(all_y)), float(np.max(all_y))
    if abs(x_max - x_min) < 1e-12:
        x_max = x_min + 1.0
    if abs(y_max - y_min) < 1e-12:
        y_max = y_min + 1.0

    def point(x, y):
        px = left + (float(x) - x_min) / (x_max - x_min) * (
            width - left - right)
        py = height - bottom - (float(y) - y_min) / (y_max - y_min) * (
            height - top - bottom)
        return px, py

    lines = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" '
        f'height="{height}" viewBox="0 0 {width} {height}">',
        '<rect width="100%" height="100%" fill="white"/>',
        f'<text x="{width / 2}" y="28" text-anchor="middle" '
        f'font-family="sans-serif" font-size="18">{html.escape(title)}</text>',
        f'<line x1="{left}" y1="{height-bottom}" x2="{width-right}" '
        f'y2="{height-bottom}" stroke="#333"/>',
        f'<line x1="{left}" y1="{top}" x2="{left}" y2="{height-bottom}" '
        f'stroke="#333"/>',
    ]
    for tick in range(6):
        ratio = tick / 5
        x = left + ratio * (width - left - right)
        y = height - bottom - ratio * (height - top - bottom)
        x_value = x_min + ratio * (x_max - x_min)
        y_value = y_min + ratio * (y_max - y_min)
        lines.extend([
            f'<line x1="{x:.2f}" y1="{top}" x2="{x:.2f}" '
            f'y2="{height-bottom}" stroke="#e5e7eb"/>',
            f'<text x="{x:.2f}" y="{height-bottom+22}" text-anchor="middle" '
            f'font-family="sans-serif" font-size="11">{x_value:.2f}</text>',
            f'<line x1="{left}" y1="{y:.2f}" x2="{width-right}" '
            f'y2="{y:.2f}" stroke="#e5e7eb"/>',
            f'<text x="{left-10}" y="{y+4:.2f}" text-anchor="end" '
            f'font-family="sans-serif" font-size="11">{y_value:.3f}</text>',
        ])
    for name, xs, ys, color in series:
        points = " ".join(
            f"{px:.2f},{py:.2f}" for px, py in
            (point(x, y) for x, y in zip(xs, ys)))
        lines.append(f'<polyline points="{points}" fill="none" '
                     f'stroke="{color}" stroke-width="1.6"/>')
    legend_x = left + 12
    for index, (name, _, _, color) in enumerate(series):
        y = top + 18 * index
        lines.append(f'<line x1="{legend_x}" y1="{y}" '
                     f'x2="{legend_x+20}" y2="{y}" stroke="{color}" '
                     f'stroke-width="3"/>')
        lines.append(f'<text x="{legend_x+27}" y="{y+4}" '
                     f'font-family="sans-serif" font-size="12">'
                     f'{html.escape(name)}</text>')
    lines.extend([
        f'<text x="{width/2}" y="{height-14}" text-anchor="middle" '
        f'font-family="sans-serif" font-size="13">{html.escape(x_label)}</text>',
        f'<text x="18" y="{height/2}" text-anchor="middle" '
        f'transform="rotate(-90 18 {height/2})" font-family="sans-serif" '
        f'font-size="13">{html.escape(y_label)}</text>',
        '</svg>',
    ])
    Path(path).write_text("\n".join(lines), encoding="utf-8")


def metric_row(label, metric, unit):
    if metric is None:
        return (f"<tr><th>{html.escape(label)}</th>"
                "<td colspan=\"4\">unavailable</td></tr>")
    values = "".join(
        f"<td>{metric[name]:.6f}</td>"
        for name in ("rmse", "mean", "median", "max"))
    return (f"<tr><th>{html.escape(label)} [{html.escape(unit)}]</th>"
            f"{values}</tr>")


def write_report_index(report_dir, metrics, plot_names):
    rows = "\n".join([
        metric_row("ATE translation", metrics["ate_translation_m"], "m"),
        metric_row("RPE translation", metrics["rpe_translation_m"], "m"),
        metric_row("RPE rotation", metrics["rpe_rotation_deg"], "deg"),
    ])
    plots = "\n".join(
        f'<figure><img src="{html.escape(name)}" alt="{html.escape(name)}">'
        f'<figcaption>{html.escape(name.replace("_", " ").replace(".svg", ""))}'
        "</figcaption></figure>"
        for name in plot_names)
    run_stats = metrics.get("run_statistics", {})
    coverage_text = ""
    if "trajectory_coverage" in run_stats:
        coverage_text = (
            f" Tracking coverage: {100.0 * run_stats['trajectory_coverage']:.2f}% "
            f"({int(run_stats.get('valid_trajectory_poses', 0))} / "
            f"{int(run_stats.get('frames', 0))} input frames), "
            f"LOST frames: {int(run_stats.get('lost_frames', 0))}.")
    document = f"""<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>EuRoC SLAM evaluation</title>
<style>
body {{ margin: 0; font: 15px/1.5 system-ui, sans-serif; color: #172033; background: #f5f7fa; }}
main {{ max-width: 1080px; margin: 0 auto; padding: 32px 20px 56px; }}
h1 {{ margin: 0 0 4px; font-size: 28px; }}
.meta {{ color: #526071; margin: 0 0 24px; }}
table, figure {{ background: white; border: 1px solid #dce2e8; border-radius: 6px; }}
table {{ width: 100%; border-collapse: separate; border-spacing: 0; overflow: hidden; }}
th, td {{ padding: 10px 12px; border-bottom: 1px solid #e7ebef; text-align: right; }}
th:first-child {{ text-align: left; }}
thead th {{ background: #26364a; color: white; }}
tbody tr:last-child th, tbody tr:last-child td {{ border-bottom: 0; }}
.plots {{ display: grid; grid-template-columns: repeat(auto-fit, minmax(420px, 1fr)); gap: 16px; margin-top: 20px; }}
figure {{ margin: 0; padding: 12px; }}
img {{ display: block; width: 100%; height: auto; }}
figcaption {{ margin-top: 6px; color: #526071; text-transform: capitalize; }}
@media (max-width: 520px) {{ .plots {{ grid-template-columns: 1fr; }} th, td {{ padding: 8px 6px; font-size: 12px; }} }}
</style>
</head>
<body><main>
<h1>EuRoC SLAM evaluation</h1>
<p class="meta">{metrics['associated_poses']} / {metrics['trajectory_poses']} poses associated
({100.0 * metrics['association_ratio']:.2f}%), RPE delta {metrics['rpe_delta_seconds']:.2f} s.{coverage_text}</p>
<table>
<thead><tr><th>Metric</th><th>RMSE</th><th>Mean</th><th>Median</th><th>Max</th></tr></thead>
<tbody>{rows}</tbody>
</table>
<section class="plots">{plots}</section>
</main></body></html>
"""
    (Path(report_dir) / "index.html").write_text(document, encoding="utf-8")


def save_report(report_dir, metrics, aligned, details):
    report_dir = Path(report_dir)
    report_dir.mkdir(parents=True, exist_ok=True)
    (report_dir / "metrics.json").write_text(
        json.dumps(metrics, indent=2, sort_keys=True), encoding="utf-8")
    gt = details["matched_gt"]
    write_svg(report_dir / "trajectory_xy.svg", "Aligned trajectory",
              [("estimate", aligned[:, 0, 3], aligned[:, 1, 3], "#2563eb"),
               ("ground truth", gt[:, 0, 3], gt[:, 1, 3], "#dc2626")],
              "world x [m]", "world y [m]")
    relative_time = details["matched_times"] - details["matched_times"][0]
    write_svg(report_dir / "ate_over_time.svg", "ATE over time",
              [("ATE", relative_time, details["ate_errors"], "#7c3aed")],
              "time [s]", "translation error [m]")
    plot_names = ["trajectory_xy.svg", "ate_over_time.svg"]
    if len(details["rpe_times"]):
        rpe_time = details["rpe_times"] - details["matched_times"][0]
        write_svg(report_dir / "rpe_translation.svg",
                  "RPE translation over time",
                  [("RPE translation", rpe_time,
                    details["rpe_translation_errors"], "#059669")],
                  "time [s]", "translation error [m]")
        write_svg(report_dir / "rpe_rotation.svg",
                  "RPE rotation over time",
                  [("RPE rotation", rpe_time,
                    details["rpe_rotation_errors"], "#ea580c")],
                  "time [s]", "rotation error [deg]")
        plot_names.extend(["rpe_translation.svg", "rpe_rotation.svg"])
    write_report_index(report_dir, metrics, plot_names)


def main():
    parser = argparse.ArgumentParser(
        description="Compute SE(3)-aligned ATE and time-based RPE for EuRoC")
    parser.add_argument("--trajectory", required=True)
    parser.add_argument("--dataset", required=True,
                        help="EuRoC mav0 directory")
    parser.add_argument("--max-time-diff", type=float, default=0.02)
    parser.add_argument("--rpe-delta", type=float, default=1.0,
                        help="RPE interval in seconds")
    parser.add_argument("--aligned-output")
    parser.add_argument("--json-output")
    parser.add_argument("--report-dir",
                        help="write metrics.json and dependency-free SVG plots")
    args = parser.parse_args()

    dataset = Path(args.dataset)
    est_times, est_poses = read_tum(args.trajectory)
    body_from_camera = read_cam0_extrinsic(dataset / "cam0/sensor.yaml")
    gt_times, gt_poses = read_euroc_groundtruth(
        dataset / "state_groundtruth_estimate0/data.csv", body_from_camera)
    pairs, aligned, ate, rpe_t, rpe_r, details = evaluate(
        est_times, est_poses, gt_times, gt_poses, args.max_time_diff,
        args.rpe_delta)

    metrics = {
        "trajectory_poses": int(len(est_times)),
        "associated_poses": int(len(pairs)),
        "association_ratio": float(len(pairs) / max(1, len(est_times))),
        "rpe_delta_seconds": args.rpe_delta,
        "ate_translation_m": ate,
        "rpe_translation_m": rpe_t,
        "rpe_rotation_deg": rpe_r,
    }
    run_statistics = read_run_statistics(
        Path(args.trajectory).resolve().parent / "statistics.txt")
    if run_statistics:
        metrics["run_statistics"] = run_statistics

    print(f"associated poses: {len(pairs)} / {len(est_times)}")
    if "trajectory_coverage" in run_statistics:
        print("trajectory coverage: "
              f"{100.0 * run_statistics['trajectory_coverage']:.2f}% "
              f"({int(run_statistics.get('valid_trajectory_poses', 0))} / "
              f"{int(run_statistics.get('frames', 0))} input frames)")
    print("ATE translation [m]: "
          f"RMSE={ate['rmse']:.6f}, mean={ate['mean']:.6f}, "
          f"median={ate['median']:.6f}, max={ate['max']:.6f}")
    print(f"RPE delta: {args.rpe_delta:.3f} s")
    if rpe_t is None:
        print("RPE translation [m]: unavailable (no valid time pairs)")
        print("RPE rotation [deg]: unavailable (no valid time pairs)")
    else:
        print("RPE translation [m]: "
              f"RMSE={rpe_t['rmse']:.6f}, mean={rpe_t['mean']:.6f}, "
              f"median={rpe_t['median']:.6f}, max={rpe_t['max']:.6f}")
        print("RPE rotation [deg]: "
              f"RMSE={rpe_r['rmse']:.6f}, mean={rpe_r['mean']:.6f}, "
              f"median={rpe_r['median']:.6f}, max={rpe_r['max']:.6f}")
    if args.aligned_output:
        save_aligned(args.aligned_output, pairs, est_times, aligned)
        print(f"aligned trajectory: {args.aligned_output}")
    if args.json_output:
        Path(args.json_output).write_text(
            json.dumps(metrics, indent=2, sort_keys=True), encoding="utf-8")
        print(f"JSON metrics: {args.json_output}")
    if args.report_dir:
        save_report(args.report_dir, metrics, aligned, details)
        print(f"evaluation report: {args.report_dir}")


if __name__ == "__main__":
    main()
