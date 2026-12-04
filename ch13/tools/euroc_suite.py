"""Run both EuRoC sensor modes and collect their results in one report."""
import argparse
import csv
import html
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys

import run_project as project
from mapping_depth_config import add_depth_mode_argument, resolve_depth_mode

MODES = {"stereo": "纯双目", "imu": "双目＋IMU"}
NAMES = {"vins": "VINS-Fusion", "orb": "ORB-SLAM3"}
ERRORS = (AssertionError, ImportError, KeyError, OSError, RuntimeError, ValueError, subprocess.SubprocessError)


def input_stamps(dataset, limit, orb):
    # Match the VINS replay's IMU-bounded input, including its one-second lead-in.
    imu_file = dataset / "mav0/imu0/data.csv"
    with imu_file.open() as stream:
        imu = [int(row[0]) for row in csv.reader(stream) if row and not row[0].startswith("#")]
    stamps = [stamp for stamp in orb.input_stamps(dataset, 0)
              if imu[0] + 1_000_000_000 <= stamp < imu[-1]]
    if len(stamps) < 3:
        raise ValueError(f"{dataset.name} 在有效 IMU 时段内的双目图像不足")
    return stamps[:limit or None]


def run_estimator(engine, sequence, mode, run, out, stamps, viewer, orb):
    if engine == "orb":
        orb.run_example(project.PROJECT, sequence, mode, stamps, out, viewer, run, project.monitored)
        orb.evaluate_mode(project.PROJECT / sequence, sequence, mode, out, stamps, None)
        return out / "trajectory_body_final.tum"

    env = {**os.environ, "EUROC_RECORD_TRACKS": "1", "CH13_COMPACT_GRAPH": "1",
           "CH13_MAX_FRAMES": str(len(stamps))}
    # A full replay keeps the standard pose-graph check in the existing runner.
    if len(stamps) == len(input_stamps(project.PROJECT / sequence, 0, orb)):
        env.pop("CH13_MAX_FRAMES")
    project.monitored([sys.executable, project.PROJECT / "tools/euroc/run_offline.py",
                       sequence, mode, "--project", project.PROJECT, "--run-root", out.parent.parent],
                      run, env)
    metadata = dict(line.split("=", 1) for line in (out / "input.txt").read_text().splitlines())
    if tuple(int(metadata[key]) for key in ("begin_ns", "end_ns", "pairs")) != (
            stamps[0], stamps[-1], len(stamps)):
        raise RuntimeError(f"{sequence}/{mode} 的 VINS 输入与共同帧区间不一致")
    return out / "trajectory_body_loop.tum"


def export_mode(engine, sequence, mode, run, row, stamps, truth, viewer, binary, orb,
                analyze, tsdf, depth, primary_depth, reference):
    out = run / engine / sequence / mode
    row["directory"] = str(out.relative_to(run))
    print(f"回放 {sequence} / {NAMES[engine]} / {MODES[mode]}，共 {len(stamps)} 对图像", flush=True)
    trajectory = run_estimator(engine, sequence, mode, run, out, stamps, viewer, orb)
    export_trajectory(engine, sequence, mode, out, trajectory, run, row, stamps, truth,
                      binary, analyze, tsdf, depth, primary_depth, reference)


def export_trajectory(engine, sequence, mode, out, trajectory, run, row, stamps, truth,
                      binary, analyze, tsdf, depth, primary_depth, reference):
    if engine == "vins":
        metrics, *_ = analyze.mode_result(out, *truth)
        (out / "metrics.json").write_text(json.dumps(metrics, indent=2) + "\n")
    times, poses = analyze.evaluation.read_tum(trajectory)
    if len(times) < 3:
        raise RuntimeError("可评测的位姿不足 3 帧")
    row["poses"] = len(times)
    row["pose_coverage_percent"] = 100.0 * len(times) / len(stamps)
    metrics, aligned, details, rotation, shift = analyze.score(times, poses, *truth)
    row["ate_m"] = metrics["fully_aligned_ate_m"]
    rpe = metrics["rpe_1s_translation_m"]
    row["rpe_1s_m"] = rpe["rmse"] if rpe else None
    analyze.plot_trajectory(out, sequence, {NAMES[engine]: (aligned, details)})
    print(f"重建 {sequence} / {NAMES[engine]} / {MODES[mode]}", flush=True)
    stage_errors = []
    try:
        depth.export_maps(project.PROJECT / sequence / "mav0", out, times, poses, rotation, shift,
                          primary_depth, reference)
    except ERRORS as exc:
        stage_errors.append(f"稠密点云：{exc or type(exc).__name__}")
    try:
        if not binary.is_file():
            tsdf.compile_mapper(binary)
        tsdf.build_mesh(binary, sequence, trajectory, out)
    except ERRORS as exc:
        stage_errors.append(f"TSDF：{exc or type(exc).__name__}")
    if engine == "vins":
        try:
            project.monitored([sys.executable, project.PROJECT / "tools/euroc/render_replay.py",
                               sequence, out, out / "replay.mp4"], run)
        except ERRORS as exc:
            stage_errors.append(f"特征动画：{exc or type(exc).__name__}")
    if stage_errors:
        raise RuntimeError("。".join(stage_errors))


def compare_common(run, rows, truth, orb, analyze):
    import numpy as np

    candidates = []
    for row in rows:
        file = "trajectory_body_loop.tum" if row["estimator"] == "vins" else "trajectory_body_final.tum"
        path = run / row["directory"] / file
        if path.is_file():
            stamps, poses = orb.load_trajectory(path, "s")
            if len(stamps) >= 3:
                candidates.append((row, stamps, poses))
    if len(candidates) < 2:
        return
    common = candidates[0][1]
    for _, stamps, _ in candidates[1:]:
        common = np.intersect1d(common, stamps)
    if len(common) < 3 or len(analyze.evaluation.associate(common * 1e-6, truth[0], 0.01)) < 3:
        return
    series = {}
    for row, stamps, poses in candidates:
        result, aligned, details, *_ = analyze.score(
            common * 1e-6, poses[np.searchsorted(stamps, common)], *truth)
        row["common_poses"] = result["associated"]
        row["common_ate_m"] = result["fully_aligned_ate_m"]
        sensor = "Stereo + IMU" if row["mode"] == "imu" else "Stereo"
        series[f"{NAMES[row['estimator']]} | {sensor}"] = aligned, details
    output = run / "comparisons" / rows[0]["sequence"]
    output.mkdir(parents=True, exist_ok=True)
    analyze.plot_trajectory(output, rows[0]["sequence"], series, title="Common camera times | SE(3)")


def depth_report(run, folders, number):
    fields = ("sequence", "estimator", "mode", "depth_mode", "frames", "vertices",
              "median_cm", "p95_cm", "coverage_percent", "matching_s", "processing_s",
              "candidate_points", "confirmed_points", "reference_region_points", "ply")
    entries = []
    for row, directory in folders:
        path = directory / "dense_metrics.json"
        if not path.is_file():
            continue
        metadata = json.loads(path.read_text())
        for result in metadata["results"]:
            entries.append({
                **{key: row[key] for key in fields[:3]}, **result,
                "ply": (directory / result["ply"]).relative_to(run).as_posix(),
            })
    with (run / "depth_comparison.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerows(entries)
    content = [
        "<h2>稠密点云深度模式对照</h2><p><a href='depth_comparison.csv'>点云对照 CSV</a></p>",
        "<p>每组复用同一份位姿、同一批双目帧和同一份 SGBM 视差。"
        "误差是重建点到参考扫描的最近距离。每组使用距原版点云 20 cm 内的参考点作为固定评价区域。覆盖率是"
        "其中距重建点不超过 10 cm 的参考点比例。处理耗时含置信度检查和体素融合，共享的双目计算另计。"
        "下面的对照针对 PLY 点云。</p>",
        "<table><tr><th>序列</th><th>估计器</th><th>传感器</th><th>深度模式</th><th>图像对</th>"
        "<th>点数</th><th>中位误差 cm</th><th>P95 cm</th><th>覆盖率 %</th>"
        "<th>共享双目计算 s</th><th>单模式处理 s</th><th>确认点</th><th>点云</th></tr>",
    ]
    for row in entries:
        cells = [row["sequence"], NAMES[row["estimator"]], MODES[row["mode"]], row["depth_mode"],
                 *(number(row, key) for key in ("frames", "vertices", "median_cm", "p95_cm",
                                                "coverage_percent", "matching_s", "processing_s",
                                                "confirmed_points"))]
        content.append("<tr>" + "".join(f"<td>{html.escape(str(value))}</td>" for value in cells)
                       + f"<td><a href='{html.escape(row['ply'])}'>PLY</a></td></tr>")
    if not entries:
        content.append("<tr><td colspan='13'>本次运行尚无可对照的点云。</td></tr>")
    return content + ["</table>"]


def write_report(run, rows, manifest):
    numeric_fields = ("input_pairs", "poses", "pose_coverage_percent", "ate_m", "rpe_1s_m",
                      "common_poses", "common_ate_m")
    fields = ("sequence", "estimator", "mode", *numeric_fields, "status", "error", "directory")
    with (run / "comparison.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)
    esc = html.escape

    def number(row, key):
        value = row.get(key)
        return f"{value:.4f}" if isinstance(value, float) else str(value) if value is not None else "—"

    content = [
        "<!doctype html><html lang='zh-CN'><meta charset='utf-8'><title>EuRoC 对照</title>",
        "<style>body{font:15px system-ui,sans-serif;margin:40px;color:#202732}table{border-collapse:collapse}"
        "th,td{border:1px solid #dde2e6;padding:8px;text-align:left}a{color:#185b95}img{max-width:700px;width:100%}</style>",
        "<h1>EuRoC 双目与双目＋IMU 对照</h1>",
        f"<p>运行状态 {esc(manifest['status'])}。<a href='comparison.csv'>指标 CSV</a> · "
        "<a href='manifest.json'>运行参数</a> · <a href='resources.csv'>资源记录</a></p>",
        "<p>共有时刻 ATE 使用本序列有效轨迹共有的位姿时刻，按真值做保持尺度的 SE(3) 对齐。"
        "各自 ATE 与 RPE 用本次有效位姿计算。VINS 的位姿更新频率低于图像频率。</p>",
        "<table><tr><th>序列</th><th>算法</th><th>模式</th><th>输入图像对</th><th>输出位姿</th>"
        "<th>输出比例 %</th><th>ATE m</th><th>1 秒 RPE m</th><th>共有位姿数</th><th>共有时刻 ATE m</th><th>状态</th><th>产物</th></tr>",
    ]
    previous = manifest.get("previous_suite_report")
    if previous:
        link = Path(previous).as_uri()
        content.insert(4, f"<p><a href='{esc(link)}'>打开本次之前的 EuRoC 对照报告</a></p>")
    if manifest["arguments"]["max_frames"]:
        content.insert(4, "<p>本次限制了回放帧数，结果用于检查流程。</p>")
    folders = []
    for row in rows:
        directory = run / row["directory"]
        artifacts = (("trajectory.png", "轨迹图"), ("replay.mp4", "VINS 特征与位姿动画"),
                     ("dense_map.ply", "主点云"), ("topdown.png", "点云俯视图"),
                     ("dense_metrics.json", "建图指标"), ("dense_input_frames.csv", "建图帧"),
                     ("dense_mesh.ply", "TSDF 网格"), ("metrics.json", "详细指标"),
                     ("orb_diagnostics.html", "ORB 逐帧位姿诊断"), ("orb_exit.json", "退出异常与轨迹验证"),
                     ("console.log", "ORB 日志"),
                     ("vins_fusion_node.log", "VINS 日志"))
        links = " · ".join(f"<a href='{esc(row['directory'])}/{file}'>{label}</a>"
                           for file, label in artifacts if (directory / file).is_file())
        cells = [row["sequence"], NAMES[row["estimator"]], MODES[row["mode"]],
                 *(number(row, key) for key in numeric_fields), row["status"]]
        error = "<br>" + esc(row["error"]) if row.get("error") else ""
        content.append("<tr>" + "".join(f"<td>{esc(str(value))}</td>" for value in cells)
                       + f"<td>{links}{error}</td></tr>")
        folders.append((row, directory))
    content.append("</table>")
    if manifest["arguments"].get("compare_depth"):
        content.extend(depth_report(run, folders, number))
    for path in sorted(run.glob("comparisons/*/trajectory.png")):
        relative = path.relative_to(run).as_posix()
        content.append(f"<h2>{esc(path.parent.name)} 共有时刻轨迹</h2>"
                       f"<a href='{esc(relative)}'><img src='{esc(relative)}' alt='对照轨迹'></a>")
    for row, directory in folders:
        if (directory / "topdown.png").is_file():
            heading = f"{row['sequence']} / {NAMES[row['estimator']]} / {MODES[row['mode']]}"
            content.append(f"<h2>{esc(heading)}</h2><img src='{esc(row['directory'])}/topdown.png' "
                           "alt='重建点云的二维俯视投影'>")
    content.append("<p>二维图展示点云的 XY 投影与高度颜色。地面机器人导航地图可在 Gazebo 建图入口导出。</p></html>")
    (run / "report.html").write_text("\n".join(content), encoding="utf-8")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("estimator", nargs="?", choices=("vins", "orb", "both"), default="both")
    parser.add_argument("sequence", nargs="?", choices=(*project.SEQUENCES, "all"), default="V1_01_easy")
    parser.add_argument("--sensor-mode", choices=("both", *MODES), default="both",
                        help="选择纯双目、双目＋IMU，或分别跑两者")
    add_depth_mode_argument(parser)
    parser.add_argument("--compare-depth", action="store_true",
                        help="每份轨迹都生成 legacy 与 edge_consistency 点云并对照参考扫描")
    parser.add_argument("--headless", action="store_true", help="关闭 ORB 实时窗口，报告和地图照常生成")
    parser.add_argument("--max-frames", type=int, default=0, help="限制图像对数量（0 为全序列）")
    parser.add_argument("--output", type=Path, default=project.RESULTS / "euroc-suite")
    parser.add_argument("--check", action="store_true", help="检查依赖和输入")
    args = parser.parse_args()
    if args.max_frames != 0 and args.max_frames < 3:
        parser.error("--max-frames 须为 0 或至少 3")
    args.output = args.output.expanduser().resolve()
    engines = ("orb", "vins") if args.estimator == "both" else (args.estimator,)
    sequences = project.names(args.sequence)
    modes = tuple(MODES) if args.sensor_mode == "both" else (args.sensor_mode,)
    viewer = "orb" in engines and bool(os.getenv("DISPLAY")) and not args.headless
    try:
        from euroc import analyze_euroc as analyze, build_tsdf as tsdf, depth_comparison as depth, orb_slam3 as orb

        args.depth_mode = resolve_depth_mode(project.PROJECT, args.depth_mode)
        analyze.cv2.setNumThreads(1)
        project.free_space(args.output)
        if "vins" in engines:
            project.check(argparse.Namespace(sequence=args.sequence, video=True, output=args.output, min_free_gb=2))
        if "orb" in engines:
            orb.preflight(project.PROJECT, sequences, modes, args.max_frames, viewer, None)
        if not shutil.which("c++") or not (project.PROJECT / "ros2_install/myslam/lib/libmyslam.so").is_file():
            raise RuntimeError("TSDF 依赖 C++ 编译器和 myslam 库，请先运行 ./run.sh build")
        stamps_by_sequence = {name: input_stamps(project.PROJECT / name, args.max_frames, orb)
                              for name in sequences}
        if args.compare_depth:
            for sequence in sequences:
                reference = project.PROJECT / sequence / "mav0/pointcloud0"
                for file in ("sensor.yaml", "data.ply"):
                    if not (reference / file).is_file():
                        raise RuntimeError(f"缺少参考扫描：{reference / file}")
        if args.check:
            print(f"检查通过。传感器：{args.sensor_mode}，主点云：{args.depth_mode}，"
                  f"深度对照：{'开启' if args.compare_depth else '关闭'}，"
                  f"ORB 窗口：{'开启' if viewer else '关闭'}。")
            return 0
        with project.run_lock("euroc-suite"):
            run, manifest = project.new_run(args.output, "euroc-suite", args)
            manifest["outputs"] = {"report": "report.html", "comparison": "comparison.csv",
                                   "resources": "resources.csv"}
            if args.compare_depth:
                manifest["outputs"]["depth_comparison"] = "depth_comparison.csv"
                old_run = project.RESULTS / "latest-euroc-suite"
                if (old_run / "report.html").is_file():
                    manifest["previous_suite_report"] = str((old_run / "report.html").resolve())
            manifest["orb_viewer"] = viewer
            (run / "manifest.json").write_text(json.dumps(manifest, ensure_ascii=False, indent=2))
            if viewer:
                os.environ.setdefault("GDK_BACKEND", "x11")
                os.environ.setdefault("QT_X11_NO_MITSHM", "1")
            os.environ.update(ROS_DOMAIN_ID=str(170 + os.getpid() % 40), ROS_LOCALHOST_ONLY="1",
                              ROS_LOG_DIR=str(run / "ros"))
            status, rows, error = "failed", [], None
            try:
                binary = run / ".tsdf_fuser"
                if "orb" in engines:
                    print(f"ORB 实时窗口{'已启用' if viewer else '已关闭'}。", flush=True)
                for sequence in sequences:
                    dataset = project.PROJECT / sequence / "mav0"
                    truth = analyze.evaluation.read_euroc_groundtruth(
                        dataset / "state_groundtruth_estimate0/data.csv", analyze.np.eye(4))
                    reference = depth.reference_tree(dataset) if args.compare_depth else None
                    stamps = stamps_by_sequence[sequence]
                    start = len(rows)
                    for engine in engines:
                        for mode in modes:
                            if shutil.disk_usage(run).free < 512 * 2**20:
                                raise RuntimeError("磁盘余量低于 512 MiB，已保存已有产物")
                            row = {"sequence": sequence, "estimator": engine, "mode": mode,
                                   "input_pairs": len(stamps), "status": "complete"}
                            rows.append(row)
                            try:
                                export_mode(engine, sequence, mode, run, row, stamps, truth,
                                            viewer, binary, orb, analyze, tsdf, depth, args.depth_mode, reference)
                            except ERRORS as exc:
                                row.update(status="partial", error=str(exc) or type(exc).__name__)
                                print(f"  {NAMES[engine]} / {MODES[mode]}：{row['error']}", flush=True)
                    compare_common(run, rows[start:], truth, orb, analyze)
                status = "complete" if all(row["status"] == "complete" for row in rows) else "partial"
            except KeyboardInterrupt:
                status, error = "interrupted", "用户中断"
            except ERRORS as exc:
                error = str(exc) or type(exc).__name__
                print(error, file=sys.stderr)
            finally:
                binary.unlink(missing_ok=True)
                project.finish(run, manifest, status, error)
                write_report(run, rows, manifest)
                print(f"状态 {status}，打开 {run / 'report.html'}", flush=True)
            return 0 if status == "complete" else 130 if status == "interrupted" else 1
    except ERRORS as exc:
        parser.exit(1, f"EuRoC 停止：{exc}\n")


if __name__ == "__main__":
    raise SystemExit(main())
