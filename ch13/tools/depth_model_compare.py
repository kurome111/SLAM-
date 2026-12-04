#!/usr/bin/env python3
"""Compare pretrained Fast-FoundationStereo and SGBM on one existing EuRoC trajectory."""
import argparse
import csv
import html
import json
from pathlib import Path
import shutil
from tempfile import mkdtemp
from uuid import uuid4

import run_project as project
from euroc import analyze_euroc as analyze, depth_comparison as evaluation


def write_json(path, data):
    path.write_text(json.dumps(data, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")


def prepare(args):
    source = args.source
    sequence = args.sequence or (source.parent.name if source else "V1_01_easy")
    if sequence not in project.SEQUENCES:
        raise ValueError("无法从结果目录判断序列，请指定 --sequence")
    if source is None:
        source = project.RESULTS / f"latest-euroc-suite/orb/{sequence}/imu"
    source = source.expanduser().resolve()
    # Existing suite writes the finalized body-frame trajectory under these two names.
    trajectories = [path for name in ("trajectory_body_final.tum", "trajectory_body_loop.tum")
                    if (path := source / name).is_file()]
    if len(trajectories) != 1:
        raise ValueError(f"结果目录须有一份 ORB 或 VINS 的最终 TUM 轨迹：{source}")
    with (source / "dense_input_frames.csv").open(newline="") as stream:
        stamps = list(dict.fromkeys(int(row["image_stamp_ns"]) for row in csv.DictReader(stream)))
    stamps = stamps[:args.max_pairs or None]
    if len(stamps) < 3:
        raise ValueError("至少要有三对已用于建图的双目图像")
    settings = json.loads((source / "dense_metrics.json").read_text())["settings"]
    dataset = project.PROJECT / sequence / "mav0"
    (width, height), rectify_maps, projection, fx_baseline, _, _ = analyze.stereo_rectification(dataset)
    datafiles = analyze.stereo_files(dataset)
    if any(stamp not in files for files in datafiles for stamp in stamps):
        raise ValueError(f"{sequence} 的双目时间戳与原运行记录不一致")

    args.output.mkdir(parents=True, exist_ok=True)
    bundle = Path(mkdtemp(prefix=f"{sequence}-", dir=args.output)).resolve()
    (bundle / "left").mkdir()
    (bundle / "right").mkdir()
    for stamp in stamps:
        images = analyze.read_rectified_stereo(dataset, datafiles, rectify_maps, stamp)
        for side, image in zip(("left", "right"), images):
            path = bundle / side / f"{stamp}.png"
            if not analyze.cv2.imwrite(str(path), image):
                raise OSError(f"无法写入 {path}")
    shutil.copyfile(trajectories[0], bundle / "trajectory.tum")
    shutil.copyfile(Path(__file__).with_name("euroc") / "infer_fast_foundation.py",
                    bundle / "infer_fast_foundation.py")
    write_json(bundle / "bundle.json", {
        "format": "ch13-stereo-bundle-v1", "id": uuid4().hex,
        "sequence": sequence, "source_run": str(source),
        "width": width, "height": height, "projection": projection.tolist(),
        "fx_baseline": fx_baseline, "settings": settings,
        "stamps_ns": stamps,
    })
    print(f"已准备 {sequence} 的 {len(stamps)} 对校正图像：{bundle}")
    print(f"本机 CPU 推理：./run_depth_model.sh infer '{bundle}'")


def infer_cpu(args):
    from euroc.infer_fast_foundation import infer, onnx_cpu_predictor

    bundle = args.bundle.expanduser().resolve()
    output = bundle / "predictions"
    if output.exists():
        raise FileExistsError(f"输出已经存在，可以进入 compare 步骤：{output}")
    model_path = args.onnx.expanduser().resolve()
    predict, backend = onnx_cpu_predictor(model_path, args.threads)
    infer(bundle, output, model_path, predict, backend)


def write_report(output, metadata, inference, rows, frames, region_size):
    def value(item):
        return "—" if item is None else f"{item:.4f}" if isinstance(item, float) else str(item)

    with (output / "comparison.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    write_json(output / "comparison.json", {
        "bundle": metadata, "inference": inference, "frames": frames,
        "reference_region_points": region_size, "results": rows,
    })
    columns = ("depth_mode", "image_pairs", "vertices", "median_cm", "p95_cm", "coverage_percent",
               "depth_stage_s", "processing_s")
    table = []
    for row in rows:
        cells = [html.escape(value(row[column])) for column in columns]
        table.append("<tr>" + "".join(f"<td>{cell}</td>" for cell in cells)
                     + f"<td><a href='{html.escape(row['ply'])}'>PLY</a></td></tr>")
    sequence = html.escape(metadata["sequence"])
    device = html.escape(inference["device"])
    weights = html.escape(inference["weights"])
    backend = html.escape(inference.get("backend", "PyTorch CUDA"))
    (output / "report.html").write_text("\n".join([
        "<!doctype html><html lang='zh-CN'><meta charset='utf-8'><title>EuRoC 双目深度模型对照</title>",
        "<style>body{font:15px system-ui,sans-serif;margin:32px;color:#202732}"
        "table{border-collapse:collapse}th,td{border:1px solid #dbe1e8;padding:8px;text-align:left}"
        "img{max-width:100%;height:auto}</style>",
        f"<h1>{sequence} 双目深度模型对照</h1>",
        "<p><a href='comparison.csv'>指标 CSV</a> · <a href='comparison.json'>参数与帧记录</a></p>",
        f"<p>三组共用 {len(frames)} 对图像、同一条位姿轨迹和同一套融合参数。"
        f"模型权重 {weights}，推理设备 {device}，后端 {backend}。</p>",
        f"<p>点云误差为重建点到参考扫描的最近距离。覆盖率在距原版点云 20 cm 内的 "
        f"{region_size} 个参考点上统计，命中阈值为 10 cm。</p>",
        "<p>SGBM 两行共用同一轮 CPU 匹配，耗时只测一次。模型一行记录所选设备的前向耗时，"
        "文件读写另计。两种深度耗时的统计范围和运行设备可能不同。"
        "融合及后处理耗时单独记录。</p>",
        "<table><tr><th>深度模式</th><th>图像对</th><th>点数</th><th>中位误差 cm</th>"
        "<th>P95 cm</th><th>覆盖率 %</th><th>深度阶段 s</th><th>融合及后处理 s</th><th>点云</th></tr>",
        *table, "</table>", "<h2>同尺度俯视图</h2>",
        "<img src='topdown.png' alt='三种深度方法在同一参考坐标系下的点云俯视图'>",
        "</html>",
    ]), encoding="utf-8")


def compare(args):
    bundle = args.bundle.expanduser().resolve()
    predictions = args.predictions.expanduser().resolve() if args.predictions else bundle / "predictions"
    metadata = json.loads((bundle / "bundle.json").read_text(encoding="utf-8"))
    if metadata["format"] != "ch13-stereo-bundle-v1" or metadata["sequence"] not in project.SEQUENCES:
        raise ValueError("无法识别的 EuRoC 双目图像包")
    if not (predictions / "inference.json").is_file():
        raise FileNotFoundError(f"缺少模型推理记录，请先生成 predictions 目录：{predictions}")
    inference = json.loads((predictions / "inference.json").read_text(encoding="utf-8"))
    stamps = metadata["stamps_ns"]
    if inference["bundle_id"] != metadata["id"] or inference["frames"] != len(stamps):
        raise ValueError("预测结果和输入图像不属于同一个包")
    for stamp in stamps:
        if not (predictions / f"{stamp}.npy").is_file():
            raise FileNotFoundError(f"缺少时间戳 {stamp} 的模型深度图")

    dataset = project.PROJECT / metadata["sequence"] / "mav0"
    size, _, projection, fx_baseline, _, _ = analyze.stereo_rectification(dataset)
    if (size != (metadata["width"], metadata["height"])
            or not analyze.np.allclose(projection, metadata["projection"])
            or not analyze.np.isclose(fx_baseline, metadata["fx_baseline"])):
        raise ValueError("当前双目校正与输入图像包的参数不一致")
    times, trajectory = analyze.evaluation.read_tum(bundle / "trajectory.tum")
    truth = analyze.evaluation.read_euroc_groundtruth(
        dataset / "state_groundtruth_estimate0/data.csv", analyze.np.eye(4))
    _, _, _, rotation, shift = analyze.score(times, trajectory, *truth)
    maps, frames, sgbm_s = analyze.dense_modes(
        dataset, times, trajectory, rotation, shift, metadata["settings"], tuple(evaluation.LABELS),
        selected_stamps=stamps, model_depth=lambda stamp: analyze.np.load(
            predictions / f"{stamp}.npy", allow_pickle=False))
    scores, region_size = evaluation.score_maps(maps, evaluation.reference_tree(dataset))
    if not len(maps["legacy"].points) or not region_size:
        raise RuntimeError("原版 SGBM 点云与参考扫描间没有有效评价区域，请增加建图帧")
    output = Path(mkdtemp(prefix="comparison-", dir=bundle))
    rows = []
    for mode, reconstruction in maps.items():
        filename = f"dense_{mode}.ply"
        analyze.write_ply(output / filename, reconstruction.points, reconstruction.gray)
        rows.append({"depth_mode": mode, "image_pairs": len(frames), "vertices": len(reconstruction.points),
                     **scores[mode], "depth_stage_s": inference["forward_total_s"]
                     if mode == "fast_foundation_stereo" else sgbm_s,
                     "processing_s": reconstruction.processing_s, "ply": filename})
    evaluation.plot_topdown(output, dataset, maps, trajectory[:, :3, 3] @ rotation.T + shift)
    write_report(output, metadata, inference, rows, frames, region_size)
    print(f"对照报告：{output / 'report.html'}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    build = commands.add_parser("prepare", help="复用已有轨迹，导出本次模型推理所需的校正图像")
    build.add_argument("--sequence", choices=project.SEQUENCES)
    build.add_argument("--source", type=Path, help="已有 EuRoC 对照中的某个 IMU 或 stereo 模式目录")
    build.add_argument("--max-pairs", type=int, default=0, help="只导出前 N 对建图帧，0 表示全部")
    build.add_argument("--output", type=Path, default=project.RESULTS / "depth-model")
    inference = commands.add_parser("infer", help="在本机用 ONNX Runtime CPU 推理")
    inference.add_argument("bundle", type=Path)
    inference.add_argument("--onnx", type=Path, default=project.RESULTS / "depth-model/models" /
                           "c_fast_foundationstereo_bp2_dynbatch_dynhw.onnx")
    inference.add_argument("--threads", type=int, default=3)
    report = commands.add_parser("compare", help="使用模型推理结果生成稠密点云对照报告")
    report.add_argument("bundle", type=Path)
    report.add_argument("--predictions", type=Path)
    args = parser.parse_args()
    analyze.cv2.setNumThreads(1)
    try:
        if args.command == "prepare":
            if args.max_pairs and args.max_pairs < 3:
                parser.error("--max-pairs 须为 0 或至少 3")
            args.output = args.output.expanduser().resolve()
            prepare(args)
        elif args.command == "infer":
            if args.threads < 1:
                parser.error("--threads 须大于 0")
            infer_cpu(args)
        else:
            compare(args)
    except (KeyError, OSError, RuntimeError, ValueError) as exc:
        parser.exit(1, f"深度对照停止：{exc}\n")


if __name__ == "__main__":
    main()
