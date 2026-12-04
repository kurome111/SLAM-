#!/usr/bin/env python3
"""Run reproducible EuRoC SLAM ablations and build a summary report."""

import argparse
import csv
import datetime
import html
import json
import subprocess
import time
from pathlib import Path


CASES = {
    "relocalization_only": {
        "enable_relocalization": "1",
        "enable_loop_closing": "0",
        "backend.run_global_ba": "0",
    },
    "pose_graph": {
        "enable_relocalization": "1",
        "enable_loop_closing": "1",
        "backend.run_global_ba": "0",
    },
    "full": {
        "enable_relocalization": "1",
        "enable_loop_closing": "1",
        "backend.run_global_ba": "1",
    },
}

CASE_DESCRIPTIONS = {
    "relocalization_only": "ORB relocalization, no loop constraints",
    "pose_graph": "relocalization plus loop pose-graph optimization",
    "full": "pose graph followed by global bundle adjustment",
}


def read_statistics(path):
    values = {}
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


def run(command, dry_run):
    print("+", " ".join(str(item) for item in command), flush=True)
    started = time.perf_counter()
    if not dry_run:
        subprocess.run(command, check=True)
    return time.perf_counter() - started


def metric_rmse(metrics, key):
    value = metrics.get(key)
    return None if value is None else value.get("rmse")


def format_metric(value, digits):
    return "n/a" if value is None else f"{value:.{digits}f}"


def write_html_summary(path, rows):
    table_rows = []
    for row in rows:
        table_rows.append(
            "<tr>"
            f"<th>{html.escape(row['case'])}</th>"
            f"<td>{row['ate_rmse_m']:.4f}</td>"
            f"<td>{format_metric(row['rpe_translation_rmse_m'], 4)}</td>"
            f"<td>{format_metric(row['rpe_rotation_rmse_deg'], 3)}</td>"
            f"<td>{100 * row['coverage']:.1f}%</td>"
            f"<td>{int(row['valid_poses'])}</td>"
            f"<td>{int(row['lost_frames'])}</td>"
            f"<td>{int(row['accepted_loops'])}</td>"
            f"<td>{format_metric(row['runtime_seconds'], 1)}</td>"
            "</tr>")
    document = """<!doctype html>
<html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>EuRoC SLAM ablation</title>
<style>
body { margin:0; font:15px/1.5 system-ui,sans-serif; color:#172033; background:#f5f7fa; }
main { max-width:1100px; margin:auto; padding:32px 20px; }
h1 { margin:0 0 4px; } p { color:#526071; }
table { width:100%; border-collapse:collapse; background:white; border:1px solid #dce2e8; }
th,td { padding:10px; border-bottom:1px solid #e7ebef; text-align:right; }
th:first-child { text-align:left; } thead th { background:#26364a; color:white; }
</style></head><body><main><h1>EuRoC SLAM ablation</h1>
<p>All cases use the same frontend, random seed, dataset, and ORB relocalization.</p>
<table><thead><tr><th>Case</th><th>ATE [m]</th><th>RPE trans. [m]</th>
<th>RPE rot. [deg]</th><th>Coverage</th><th>Valid poses</th>
<th>LOST</th><th>Loops</th><th>Runtime [s]</th></tr></thead><tbody>"""
    document += "\n".join(table_rows)
    document += "</tbody></table></main></body></html>\n"
    Path(path).write_text(document, encoding="utf-8")


def main():
    parser = argparse.ArgumentParser(
        description="Compare loop/global-BA configurations on one EuRoC sequence")
    parser.add_argument("--config", default="config/euroc_headless.yaml")
    parser.add_argument("--dataset", default="V1_01_easy/mav0")
    parser.add_argument("--binary", default="bin/run_stereo_slam")
    parser.add_argument("--output-root", default="output_ablation_fair")
    parser.add_argument(
        "--cases", default="relocalization_only,pose_graph,full")
    parser.add_argument("--max-frames", type=int, default=-1)
    parser.add_argument("--dry-run", action="store_true")
    parser.add_argument(
        "--summarize-only", action="store_true",
        help="rebuild summary files from completed case directories")
    args = parser.parse_args()

    project = Path(__file__).resolve().parents[1]
    config = (project / args.config).resolve()
    dataset = (project / args.dataset).resolve()
    binary = (project / args.binary).resolve()
    output_root = (project / args.output_root).resolve()
    output_root.mkdir(parents=True, exist_ok=True)

    selected = [name.strip() for name in args.cases.split(",") if name.strip()]
    unknown = [name for name in selected if name not in CASES]
    if unknown:
        raise SystemExit(f"unknown cases: {', '.join(unknown)}")

    rows = []
    for name in selected:
        case_dir = output_root / name
        case_dir.mkdir(parents=True, exist_ok=True)
        overrides = {
            "enable_viewer": "0",
            "enable_dense_mapping": "0",
            "random_seed": "0",
            **CASES[name],
        }
        slam_command = [
            str(binary), f"--config_file={config}",
            f"--dataset_dir={dataset}", f"--output_dir={case_dir}",
            f"--max_frames={args.max_frames}", "--log_level=1",
        ]
        slam_command.append("--set=" + ",".join(
            f"{key}={value}" for key, value in overrides.items()))
        metrics_path = case_dir / "metrics.json"
        if args.summarize_only:
            required = [metrics_path, case_dir / "statistics.txt"]
            missing = [str(path) for path in required if not path.exists()]
            if missing:
                raise SystemExit(
                    "cannot summarize incomplete case: " + ", ".join(missing))
            manifest_path = case_dir / "run_manifest.json"
            manifest = (json.loads(manifest_path.read_text(encoding="utf-8"))
                        if manifest_path.exists() else {})
            runtime_seconds = manifest.get("runtime_seconds")
        else:
            runtime_seconds = run(slam_command, args.dry_run)
            if args.dry_run:
                continue
            run([
                "python3", str(project / "tools/evaluate_euroc.py"),
                "--trajectory", str(case_dir / "trajectory.txt"),
                "--dataset", str(dataset),
                "--aligned-output", str(case_dir / "trajectory_aligned.txt"),
                "--json-output", str(metrics_path),
                "--report-dir", str(case_dir / "report"),
            ], False)
        metrics = json.loads(metrics_path.read_text(encoding="utf-8"))
        statistics = read_statistics(case_dir / "statistics.txt")
        rows.append({
            "case": name,
            "ate_rmse_m": metrics["ate_translation_m"]["rmse"],
            "rpe_translation_rmse_m": metric_rmse(
                metrics, "rpe_translation_m"),
            "rpe_rotation_rmse_deg": metric_rmse(
                metrics, "rpe_rotation_deg"),
            "coverage": statistics.get("trajectory_coverage", 0.0),
            "valid_poses": statistics.get("valid_trajectory_poses", 0),
            "lost_frames": statistics.get("lost_frames", 0),
            "accepted_loops": statistics.get("accepted_loops", 0),
            "frontend_average_ms": statistics.get("frontend_average_ms", 0.0),
            "runtime_seconds": runtime_seconds,
        })
        if not args.summarize_only:
            manifest = {
                "case": name,
                "description": CASE_DESCRIPTIONS[name],
                "generated_utc": datetime.datetime.now(
                    datetime.timezone.utc).isoformat(),
                "dataset": str(dataset),
                "config": str(config),
                "overrides": overrides,
                "command": slam_command,
                "runtime_seconds": runtime_seconds,
            }
            (case_dir / "run_manifest.json").write_text(
                json.dumps(manifest, indent=2, sort_keys=True) + "\n",
                encoding="utf-8")

    if args.dry_run:
        return

    fieldnames = list(rows[0].keys()) if rows else []
    with (output_root / "summary.csv").open("w", newline="",
                                             encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)

    lines = [
        "# EuRoC ablation summary", "",
        "| Case | ATE RMSE [m] | RPE trans. [m] | RPE rot. [deg] | "
        "Coverage | Valid poses | LOST frames | Loops | Frontend [ms] | Runtime [s] |",
        "|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|",
    ]
    for row in rows:
        lines.append(
            f"| {row['case']} | {row['ate_rmse_m']:.4f} | "
            f"{format_metric(row['rpe_translation_rmse_m'], 4)} | "
            f"{format_metric(row['rpe_rotation_rmse_deg'], 3)} | "
            f"{100 * row['coverage']:.1f}% | {int(row['valid_poses'])} | "
            f"{int(row['lost_frames'])} | {int(row['accepted_loops'])} | "
            f"{row['frontend_average_ms']:.2f} | "
            f"{format_metric(row['runtime_seconds'], 1)} |")
    lines.extend(["", "Cases:"])
    for name in selected:
        lines.append(f"- `{name}`: {CASE_DESCRIPTIONS[name]}.")
    (output_root / "README.md").write_text("\n".join(lines) + "\n",
                                            encoding="utf-8")
    write_html_summary(output_root / "index.html", rows)
    print(f"summary: {output_root / 'README.md'}")


if __name__ == "__main__":
    main()
