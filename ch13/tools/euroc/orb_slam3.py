"""Run the official EuRoC examples and evaluate their final Atlas trajectory."""
import csv
import hashlib
import html
import json
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import tarfile
from tempfile import TemporaryDirectory

MODES = {
    "imu": ("Stereo-Inertial", "stereo_inertial_euroc"),
    "stereo": ("Stereo", "stereo_euroc"),
}


def source(project):
    return project.parent / "3rdparty/ORB_SLAM3"


def build(project, jobs):
    root = source(project)
    if not (root / "CMakeLists.txt").is_file():
        raise RuntimeError(f"未找到官方 ORB-SLAM3 源码：{root}")
    vocab = root / "Vocabulary/ORBvoc.txt"
    if not vocab.is_file():
        with tarfile.open(root / "Vocabulary/ORBvoc.txt.tar.gz") as archive:
            with archive.extractfile("ORBvoc.txt") as compressed, vocab.with_suffix(".tmp").open("wb") as output:
                shutil.copyfileobj(compressed, output)
        vocab.with_suffix(".tmp").replace(vocab)
    pangolin = project.parent / "3rdparty/Pangolin/install"
    flags = ["-DCMAKE_BUILD_TYPE=Release",
             f"-DCMAKE_PREFIX_PATH={pangolin};{Path.home() / '.local'}"]
    bow = root / "Thirdparty/DBoW2"
    subprocess.run(["cmake", "-S", bow, "-B", bow / "build", *flags], check=True)
    subprocess.run(["cmake", "--build", bow / "build", "--parallel", str(jobs)], check=True)
    subprocess.run(["cmake", "-S", root, "-B", root / "build", *flags], check=True)
    subprocess.run(["cmake", "--build", root / "build", "--parallel", str(jobs), "--target",
                    "g2o", "stereo_inertial_euroc", "stereo_euroc"], check=True)


def settings(root, mode):
    example, binary = MODES[mode]
    path = root / "Examples" / example
    return path / binary, path / "EuRoC.yaml"


def input_stamps(dataset, limit, reference_mode=None):
    def load(camera):
        with (dataset / "mav0" / camera / "data.csv").open() as stream:
            return {int(row[0]): row[1] for row in csv.reader(stream)
                    if row and not row[0].startswith("#")}

    left, right = load("cam0"), load("cam1")
    stamps = sorted(left.keys() & right.keys())
    metadata = reference_mode / "input.txt" if reference_mode else None
    if metadata and metadata.is_file():
        values = dict(line.split("=", 1) for line in metadata.read_text().splitlines() if "=" in line)
        if {"begin_ns", "end_ns", "pairs"} <= values.keys():
            begin, end, count = (int(values[key]) for key in ("begin_ns", "end_ns", "pairs"))
            # Older exports rounded epoch nanoseconds through a double.
            matching = [stamp for stamp in stamps if begin - 1000 <= stamp <= end + 1000]
            if len(matching) != count:
                raise ValueError(f"VINS 输入清单与当前图像不一致：{metadata}")
            stamps = matching
    if limit:
        stamps = stamps[:limit]
    if len(stamps) < 3:
        raise ValueError(f"双目图像不足三对：{dataset}")
    if any(left[stamp] != f"{stamp}.png" or right[stamp] != left[stamp] for stamp in stamps):
        raise ValueError("官方 EuRoC 示例按时间戳读取两侧同名 PNG。")
    return stamps


def preflight(project, sequences, modes, limit, viewer, reference):
    root = source(project)
    for mode in modes:
        binary, config = settings(root, mode)
        if not os.access(binary, os.X_OK) or not config.is_file():
            raise RuntimeError(f"缺少 {binary} 或标定，请先运行 ./run.sh orb-build")
    if not (root / "Vocabulary/ORBvoc.txt").is_file():
        raise RuntimeError("缺少 ORB 词典，请先运行 ./run.sh orb-build")
    if viewer and not (os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")):
        raise RuntimeError("请在可显示 Pangolin 窗口的桌面终端使用 --viewer")
    for name in sequences:
        dataset = project / name
        for mode in modes:
            input_stamps(dataset, limit, reference / name / mode if reference else None)
        for sensor in ("state_groundtruth_estimate0", *(("imu0",) if "imu" in modes else ())):
            if not (dataset / "mav0" / sensor / "data.csv").is_file():
                raise RuntimeError(f"缺少 {name}/mav0/{sensor}/data.csv")
        if reference:
            for mode in modes:
                path = reference / name / mode / "trajectory_body_loop.tum"
                if not path.is_file():
                    raise RuntimeError(f"缺少 VINS 参考轨迹：{path}")


def recover_completed_viewer_export(out, stamps, returncode, viewer):
    """Accept a complete camera export after a native viewer shutdown fault."""
    import math

    if not viewer or not returncode:
        return False
    log, trajectory = out / "console.log", out / "CameraTrajectory.txt"
    if not log.is_file() or not trajectory.is_file():
        return False
    console = log.read_text(errors="replace")
    shutdown = console.rfind("\nShutdown")
    marker = "End of saving trajectory to CameraTrajectory.txt"
    if shutdown < 0 or marker not in console[shutdown:]:
        return False
    teardown = console[shutdown:].rsplit(marker, 1)[1]
    viewer_errors = ("BadDrawable", "Gtk-CRITICAL", "corrupted double-linked list",
                     "corrupted unsorted chunks", "double free")
    native_fault = returncode in (-signal.SIGABRT, -signal.SIGBUS, -signal.SIGSEGV)
    if not native_fault and not (returncode > 0 and any(error in teardown for error in viewer_errors)):
        return False

    # ORB serializes epoch nanoseconds through a double. Match the same
    # microsecond precision used by evaluate_mode without accepting bad rows.
    keys = {round(stamp / 1000) for stamp in stamps}
    recorded = []
    try:
        for line in trajectory.read_text().splitlines():
            values = [float(value) for value in line.split()]
            if len(values) != 8 or not all(math.isfinite(value) for value in values):
                return False
            stamp = round(values[0] / 1000)
            if stamp not in keys or (recorded and stamp <= recorded[-1]):
                return False
            if abs(math.hypot(*values[4:]) - 1) > 0.001:
                return False
            recorded.append(stamp)
    except ValueError:
        return False
    if len(recorded) < 3:
        return False

    # Previously generated runs have no frame log. For them, require the
    # largest-map export to reach the last input image.
    tracking = out / "orb_tracking.csv"
    full_input = recorded[-1] == round(stamps[-1] / 1000)
    if not full_input and tracking.is_file():
        with tracking.open() as stream:
            try:
                processed = {round(float(row["stamp_s"]) * 1e6) for row in csv.DictReader(stream)
                             if None not in row and None not in row.values()}
            except (KeyError, ValueError, OverflowError):
                processed = set()
        full_input = keys <= processed
    if not full_input:
        return False

    (out / "orb_exit.json").write_text(json.dumps({
        "returncode": returncode,
        "signal": signal.Signals(-returncode).name if native_fault else None,
        "result": "validated_export_after_abnormal_shutdown",
        "input_pairs": len(stamps),
        "validated_poses": len(recorded),
    }, indent=2) + "\n")
    return True


def run_example(project, name, mode, stamps, out, viewer, run, monitor):
    root = source(project)
    binary, config = settings(root, mode)
    out.mkdir(parents=True)
    times = out / "input_timestamps.txt"
    times.write_text("".join(f"{stamp}\n" for stamp in stamps))
    run_config = out / "EuRoC.yaml"
    shutil.copyfile(config, run_config)
    env = os.environ.copy()
    env.pop("CH13_ORB_VIEWER", None)
    env["CH13_ORB_DIAGNOSTICS"] = str(out.resolve())
    if viewer:
        env["CH13_ORB_VIEWER"] = "1"
    env["LD_LIBRARY_PATH"] = os.pathsep.join(filter(None, (
        str(root / "Thirdparty/g2o/lib"), str(root / "Thirdparty/DBoW2/lib"),
        str(root / "lib"), str(Path.home() / ".local/lib"), env.get("LD_LIBRARY_PATH"),
    )))
    print(f"ORB-SLAM3 {name}/{mode}：{len(stamps)} 对图像，日志 {out / 'console.log'}", flush=True)
    try:
        with (out / "console.log").open("w") as log:
            monitor([binary, root / "Vocabulary/ORBvoc.txt", run_config, project / name, times],
                    run, env, cwd=out, stdout=log, stderr=subprocess.STDOUT)
    except RuntimeError as exc:
        if not recover_completed_viewer_export(out, stamps, getattr(exc, "returncode", None), viewer):
            raise
        print(f"ORB 查看窗口退出异常，已验证相机轨迹，继续评测。记录 {out / 'orb_exit.json'}", flush=True)
    finally:
        if (out / "orb_tracking.csv").is_file() or (out / "CameraTrajectory.txt").is_file():
            try:
                from euroc import orb_diagnostics
                diagnostics = orb_diagnostics.write(out, project / name, mode)
                if diagnostics:
                    print(f"ORB 位姿诊断：{diagnostics}", flush=True)
            except (ImportError, KeyError, OSError, RuntimeError, ValueError) as exc:
                print(f"ORB 位姿诊断生成失败：{exc}", file=sys.stderr)


def left_rectified_from_body(dataset, config):
    import cv2
    import numpy as np
    import evaluate_euroc as evaluation

    fs = cv2.FileStorage(str(config), cv2.FILE_STORAGE_READ)
    try:
        def camera(i):
            prefix = f"Camera{i}."
            fx, fy, cx, cy = [fs.getNode(prefix + key).real() for key in ("fx", "fy", "cx", "cy")]
            k = np.array([[fx, 0., cx], [0., fy, cy], [0., 0., 1.]])
            d = np.array([fs.getNode(prefix + key).real() for key in ("k1", "k2", "p1", "p2")])
            return k, d

        stereo = np.linalg.inv(fs.getNode("Stereo.T_c1_c2").mat().astype(np.float64))
        size = tuple(int(fs.getNode(f"Camera.{key}").real()) for key in ("width", "height"))
        rect, *_ = cv2.stereoRectify(*camera(1), *camera(2), size, stereo[:3, :3], stereo[:3, 3],
                                    flags=cv2.CALIB_ZERO_DISPARITY)
    finally:
        fs.release()
    body_from_left = evaluation.read_cam0_extrinsic(dataset / "mav0/cam0/sensor.yaml")
    return evaluation.make_pose(np.zeros(3), rect) @ np.linalg.inv(body_from_left)


def load_trajectory(path, units):
    import numpy as np
    import evaluate_euroc as evaluation

    times, transforms = evaluation.read_tum(path)
    if units == "ns":
        times *= 1e-9
    if not len(times):
        return times, transforms.reshape(0, 4, 4)
    if not np.all(np.isfinite(times)) or not np.all(np.isfinite(transforms)):
        raise ValueError(f"轨迹包含无效值：{path}")
    times, selected = np.unique(np.rint(times * 1e6).astype(np.int64), return_index=True)
    return times, transforms[selected]


def evaluate_mode(dataset, name, mode, out, stamps, reference):
    import numpy as np
    import evaluate_euroc as evaluation
    from euroc.analyze_euroc import plot_trajectory, score, write_tum

    truth_t, truth = evaluation.read_euroc_groundtruth(
        dataset / "mav0/state_groundtruth_estimate0/data.csv", np.eye(4))
    processed = np.rint(np.asarray(stamps, dtype=np.float64) / 1000).astype(np.int64)
    estimated_path = out / "CameraTrajectory.txt"
    if estimated_path.is_file():
        times, transforms = load_trajectory(estimated_path, "ns")
    else:
        times, transforms = np.zeros(0, dtype=np.int64), np.empty((0, 4, 4))
    times, indexed, _ = np.intersect1d(times, processed, return_indices=True)
    transforms = transforms[indexed]
    if len(times) and mode == "stereo":
        transforms = transforms @ left_rectified_from_body(dataset, out / "EuRoC.yaml")
    if len(times):
        write_tum(out / "trajectory_body_final.tum", times * 1e-6, transforms)
    metrics = {
        "sequence": name,
        "mode": mode,
        "input_pairs": len(processed),
        "exported_poses": len(times),
        "coverage": len(times) / len(processed),
        "first_pose_delay_s": float((times[0] - processed[0]) * 1e-6) if len(times) else None,
        "end_without_pose_s": float((processed[-1] - times[-1]) * 1e-6) if len(times) else None,
        "gap_count_gt_035s": int(np.count_nonzero(np.diff(times) > 350000)),
        "max_interior_gap_s": float(np.diff(times).max() * 1e-6) if len(times) > 1 else None,
    }

    def assess(t, pose):
        if len(evaluation.associate(t * 1e-6, truth_t, .01)) < 3:
            return None, None
        data, aligned, details, _, _ = score(t * 1e-6, pose, truth_t, truth)
        return data, (aligned, details)

    metrics["orb_final"], trajectory = assess(times, transforms)
    series = {"ORB-SLAM3 final": trajectory} if trajectory else {}
    if reference:
        rt, rp = load_trajectory(reference / name / mode / "trajectory_body_loop.tum", "s")
        metrics["vins_coverage"] = len(np.intersect1d(processed, rt)) / len(processed)
        common, oi, vi = np.intersect1d(times, rt, return_indices=True)
        metrics["common_camera_times"] = len(common)
        metrics["orb_common"], orb = assess(common, transforms[oi])
        metrics["vins_common"], vins = assess(common, rp[vi])
        if orb and vins:
            series = {"ORB-SLAM3 final": orb, "VINS-Fusion export": vins}
    if series:
        plot_trajectory(out, f"{name} / {mode}", series,
                        title="Final trajectory vs EuRoC ground truth (SE(3) alignment)")
    (out / "metrics.json").write_text(json.dumps(metrics, indent=2) + "\n")


def build_dense_map(dataset, sequence, mode, out):
    """Reconstruct with the same stereo depth pipeline as the VINS baseline."""
    import cv2
    import numpy as np
    import evaluate_euroc as evaluation
    from euroc.analyze_euroc import DENSE_SETTINGS, dense, write_ply
    import matplotlib.pyplot as plt

    source_trajectory = out / "trajectory_body_final.tum"
    if not source_trajectory.is_file():
        raise RuntimeError(f"缺少 ORB 机体位姿：{source_trajectory}")
    stamps, poses = load_trajectory(source_trajectory, "s")
    times = stamps * 1e-6
    data = dataset / "mav0"
    truth_times, truth = evaluation.read_euroc_groundtruth(
        data / "state_groundtruth_estimate0/data.csv", np.eye(4)
    )
    associated = evaluation.associate(times, truth_times, 0.01)
    if len(associated) < 3:
        raise RuntimeError(f"有效位姿不足，无法对齐并生成点云：{source_trajectory}")
    est_index, truth_index = np.asarray(associated).T
    rotation, shift = evaluation.rigid_alignment(
        poses[est_index, :3, 3], truth[truth_index, :3, 3]
    )
    cv2.setNumThreads(1)
    points, gray, frames = dense(data, times, poses, rotation, shift, DENSE_SETTINGS)
    if not len(points) or not np.isfinite(points).all():
        raise RuntimeError(f"融合后没有有效点云：{source_trajectory}")

    with TemporaryDirectory(prefix=".orb-dense-", dir=out) as temporary:
        staging = Path(temporary)
        write_ply(staging / "orb_stereo_dense_map.ply", points, gray)
        trajectory = poses[:, :3, 3] @ rotation.T + shift
        sample = points[::max(1, (len(points) + 54999) // 55000)]
        extent = np.maximum(np.ptp(np.concatenate((points, trajectory)), axis=0), 0.2)
        fig, axes = plt.subplots(1, 2, figsize=(12, 5.6),
                                 subplot_kw={"projection": "3d"}, layout="constrained")
        try:
            views = [(37, 130, "Oblique view"), (75, 25, "Near top view")]
            for ax, (elevation, azimuth, title) in zip(axes, views):
                ax.scatter(*sample.T, c=sample[:, 2], cmap="viridis", s=0.9, alpha=0.7)
                ax.plot(*trajectory.T, color="#d1412a", lw=1.8, label="ORB-SLAM3 trajectory")
                ax.set(xlabel="X (m)", ylabel="Y (m)", zlabel="Z (m)", title=title)
                ax.set_box_aspect(extent)
                ax.view_init(elev=elevation, azim=azimuth)
            axes[0].legend(loc="upper right")
            fig.suptitle(f"{sequence} | ORB-SLAM3 {mode} | {len(points):,} stereo depth points")
            fig.savefig(staging / "orb_dense_preview.png", dpi=145)
        finally:
            plt.close(fig)
        metadata = {
            "source_trajectory": str(source_trajectory),
            "algorithm": "StereoSGBM + left-right consistency + voxel fusion",
            "settings": DENSE_SETTINGS,
            "dataset": str(data),
            "alignment": "SE(3) to EuRoC body ground truth",
            "exported_body_poses": len(times),
            "fused_depth_frames": frames,
            "vertices": len(points),
        }
        (staging / "orb_dense_metadata.json").write_text(json.dumps(metadata, indent=2) + "\n")
        for artifact in staging.iterdir():
            artifact.replace(out / artifact.name)
    print(f"{sequence}/{mode}：融合 {frames} 帧，{len(points):,} 个点", flush=True)
    print(f"点云：{out / 'orb_stereo_dense_map.ply'}", flush=True)


def report(run):
    path = run / "report.html"
    manifest = json.loads((run / "manifest.json").read_text())
    inputs = sorted(run.glob("V1_*/*/metrics.json"))
    rows = []
    for item in inputs:
        m = json.loads(item.read_text())
        for label in ("orb_final", "orb_common", "vins_common"):
            if label not in m:
                continue
            values = m[label] or {}
            rows.append({
                "sequence": m["sequence"], "mode": m["mode"], "trajectory": label,
                "orb_coverage": m["coverage"], "vins_coverage": m.get("vins_coverage"),
                "input_pairs": m["input_pairs"],
                "orb_exported_poses": m["exported_poses"], "associated": values.get("associated"),
                "ate_rmse_m": values.get("fully_aligned_ate_m"),
                "rpe_1s_translation_rmse_m": (values.get("rpe_1s_translation_m") or {}).get("rmse"),
                "rpe_1s_rotation_rmse_deg": (values.get("rpe_1s_rotation_deg") or {}).get("rmse"),
            })
    headers = ["sequence", "mode", "trajectory", "orb_coverage", "vins_coverage", "input_pairs",
               "orb_exported_poses", "associated", "ate_rmse_m",
               "rpe_1s_translation_rmse_m", "rpe_1s_rotation_rmse_deg"]
    with (run / "trajectory_metrics.csv").open("w") as stream:
        writer = csv.DictWriter(stream, fieldnames=headers)
        writer.writeheader()
        writer.writerows(rows)

    def esc(value):
        return html.escape(f"{value:.5f}" if isinstance(value, float)
                           else str(value) if value is not None else "—")

    parts = ['<!doctype html><html lang="zh-CN"><meta charset="utf-8">'
             '<title>ORB-SLAM3 EuRoC 评测</title><style>body{font:16px system-ui;max-width:1150px;'
             'margin:32px auto;padding:0 16px}td,th{padding:6px;border-bottom:1px solid #ddd}'
             'img{max-width:100%}table{border-collapse:collapse}</style>'
             '<h1>ORB-SLAM3 EuRoC 评测</h1>',
             '<p><a href="trajectory_metrics.csv">指标 CSV</a> · <a href="manifest.json">运行参数</a> · <a href="resources.csv">资源记录</a></p>',
             '<p>ORB 位姿来自官方导出的最大子地图。覆盖率为该轨迹输出数除以处理的图像对数，'
             '会受输出频率、初始化、跟踪失败和子地图选择影响。比较稳定性时也应检查轨迹间隙。ATE 使用 SE(3) 对齐，RPE 跳过超过 0.35 秒的位姿间隙。'
             'common 行使用两种算法共有的图像时刻。</p>']
    if manifest["arguments"]["max_frames"]:
        parts.append("<p><strong>短回放</strong> 结果只对应输入片段；与完整序列结果对照时，两者可用的回环历史不同。</p>")
    parts.append("<table><tr>" + "".join(f"<th>{key}</th>" for key in headers) + "</tr>")
    for row in rows:
        parts.append("<tr>" + "".join(f"<td>{esc(row[key])}</td>" for key in headers) + "</tr>")
    parts.append("</table>")
    for item in inputs:
        folder = item.parent.relative_to(run)
        parts.append(f"<h2>{esc(folder)}</h2><p><a href='{esc(folder)}/metrics.json'>子序列指标</a> · "
                     f"<a href='{esc(folder)}/console.log'>运行日志</a></p>")
        if (item.parent / "orb_exit.json").is_file():
            parts.append(f"<p>使用验证过的已保存轨迹。<a href='{esc(folder)}/orb_exit.json'>原程序退出记录</a></p>")
        if (item.parent / "trajectory.png").is_file():
            parts.append(f"<img src='{esc(folder)}/trajectory.png' alt='轨迹与误差曲线'>")
        if (item.parent / "orb_stereo_dense_map.ply").is_file():
            parts.append(f"<p><a href='{esc(folder)}/orb_stereo_dense_map.ply'>稠密点云 PLY</a> · "
                         f"<a href='{esc(folder)}/orb_dense_metadata.json'>重建参数</a></p>")
        if (item.parent / "orb_dense_preview.png").is_file():
            parts.append(f"<img src='{esc(folder)}/orb_dense_preview.png' alt='双目稠密点云预览'>")
        mesh = Path("tsdf") / folder / "dense_mesh.ply"
        if (run / mesh).is_file():
            parts.append(f"<p><a href='{esc(mesh)}'>TSDF 网格 PLY</a> · "
                         f"<a href='{esc(mesh)}.stats.txt'>TSDF 融合统计</a></p>")
    diagnoses = sorted(run.glob("V1_*/*/orb_diagnostics.html"))
    if diagnoses:
        parts.append("<h2>逐帧位姿诊断</h2><ul>")
        for item in diagnoses:
            relative = item.relative_to(run).as_posix()
            parts.append(f"<li><a href='{esc(relative)}'>{esc(item.parent.relative_to(run))}</a></li>")
        parts.append("</ul>")
    path.write_text("\n".join(parts) + "\n")
    return path


def run(args, project, run_project):
    ref = Path(args.vins_run).expanduser().resolve() if args.vins_run else None
    modes = tuple(MODES) if args.mode == "both" else (args.mode,)
    sequences = run_project.names(args.sequence)
    preflight(project, sequences, modes, args.max_frames, args.viewer, ref)
    run_project.free_space(args.output, 1)
    if args.check:
        print("ORB-SLAM3 可执行文件、词典和数据检查通过。")
        return
    with run_project.run_lock("orb"):
        directory, manifest = run_project.new_run(args.output, "orb", args)
        manifest["outputs"] = {
            "report": "report.html",
            "trajectory_metrics": "trajectory_metrics.csv",
            "resources": "resources.csv",
        }
        if ref:
            manifest["vins_reference"] = str(ref)
        metadata = source(project) / "CH13_UPSTREAM.json"
        if metadata.is_file():
            manifest["orb_upstream"] = json.loads(metadata.read_text())
        runner = Path(__file__)
        manifest["source_sha256"][str(runner.relative_to(project))] = hashlib.sha256(runner.read_bytes()).hexdigest()
        status, error = "complete", None
        try:
            for name in sequences:
                for mode in modes:
                    stamps = input_stamps(project / name, args.max_frames, ref / name / mode if ref else None)
                    out = directory / name / mode
                    run_example(project, name, mode, stamps, out, args.viewer, directory, run_project.monitored)
                    evaluate_mode(project / name, name, mode, out, stamps, ref)
                    if args.dense:
                        build_dense_map(project / name, name, mode, out)
        except KeyboardInterrupt:
            status, error = "interrupted", "用户中断"
            raise
        except BaseException as exc:
            status, error = "failed", exc
            raise
        finally:
            run_project.finish(directory, manifest, status, error)
            print(f"报告：{report(directory)}", flush=True)
