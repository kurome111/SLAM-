"""Export comparable stereo maps and score them against the EuRoC room scan."""
import csv
import json

import matplotlib.pyplot as plt
from matplotlib.colors import Normalize
import numpy as np
from scipy.spatial import cKDTree
import yaml

from euroc import analyze_euroc as analyze
from euroc.depth_consistency import EDGE_SETTINGS


REFERENCE_STRIDE = 5
REGION_RADIUS_M = 0.20
COVERAGE_DISTANCE_M = 0.10
LABELS = {"legacy": "Legacy", "edge_consistency": "Edge consistency",
          "fast_foundation_stereo": "Fast-FoundationStereo"}


def reference_tree(dataset):
    reference = dataset / "pointcloud0"
    calibration = yaml.safe_load((reference / "sensor.yaml").read_text())
    world_from_scan = np.asarray(calibration["T_WR"]["data"]).reshape(4, 4)
    with (reference / "data.ply").open("rb") as stream:
        if stream.readline().strip() != b"ply" or stream.readline().strip() != b"format ascii 1.0":
            raise ValueError(f"不支持的参考扫描格式：{reference / 'data.ply'}")
        for line in stream:
            if line.strip() == b"end_header":
                break
        else:
            raise ValueError(f"参考扫描缺少 PLY 头：{reference / 'data.ply'}")
        points = np.loadtxt(stream, dtype=np.float32, usecols=(0, 1, 2), ndmin=2)
    if not len(points) or not np.isfinite(points).all():
        raise ValueError(f"无有效参考扫描点：{reference / 'data.ply'}")
    if not np.allclose(world_from_scan, np.eye(4)):
        points = points @ world_from_scan[:3, :3].T + world_from_scan[:3, 3]
    return cKDTree(points)


def score_maps(maps, reference):
    baseline = maps["legacy"].points
    sample = reference.data[::REFERENCE_STRIDE]
    if len(baseline):
        region = cKDTree(baseline).query(sample, workers=2)[0] <= REGION_RADIUS_M
        sample = sample[region]
    else:
        sample = sample[:0]
    results = {}
    for mode, reconstruction in maps.items():
        points = reconstruction.points
        error = reference.query(points, workers=2)[0] if len(points) else None
        if len(sample) and len(points):
            distance = cKDTree(points).query(sample, workers=2)[0]
            coverage = float(100 * np.mean(distance <= COVERAGE_DISTANCE_M))
        else:
            coverage = 0.0 if len(sample) else None
        results[mode] = {
            "median_cm": float(100 * np.median(error)) if error is not None else None,
            "p95_cm": float(100 * np.percentile(error, 95)) if error is not None else None,
            "coverage_percent": coverage,
        }
    return results, len(sample)


def plot_topdown(out, dataset, maps, path):
    views = {mode: reconstruction.points[::max(1, (len(reconstruction.points) + 79999) // 80000)]
             for mode, reconstruction in maps.items()}
    world = np.concatenate([path, *views.values()])
    lo, hi = world.min(axis=0), world.max(axis=0)
    margin = np.maximum((hi - lo) * 0.04, 0.1)
    norm = Normalize(vmin=lo[2], vmax=max(hi[2], lo[2] + 0.01))
    fig, axes = plt.subplots(1, len(views), figsize=(6.2 * len(views), 5.5), layout="constrained")
    axes = np.atleast_1d(axes)
    try:
        for ax, (mode, points) in zip(axes, views.items()):
            scatter = ax.scatter(points[:, 0], points[:, 1], c=points[:, 2], norm=norm,
                                 s=0.7, cmap="viridis", alpha=0.7)
            ax.plot(path[:, 0], path[:, 1], color="#b52e33", lw=1.4, label="Estimated path")
            ax.set(xlim=(lo[0] - margin[0], hi[0] + margin[0]),
                   ylim=(lo[1] - margin[1], hi[1] + margin[1]),
                   xlabel="X (m)", ylabel="Y (m)", title=LABELS[mode], aspect="equal")
        axes[0].legend()
        fig.colorbar(scatter, ax=axes.tolist(), label="Height (m)")
        fig.suptitle(dataset.parent.name)
        fig.savefig(out / "topdown.png", dpi=145)
    finally:
        plt.close(fig)


def export_maps(dataset, out, times, poses, rotation, shift, primary, reference):
    compare = reference is not None
    modes = ("legacy", "edge_consistency") if compare else (primary,)
    maps, stamps, matching_s = analyze.dense_modes(
        dataset, times, poses, rotation, shift, analyze.DENSE_SETTINGS, modes)
    if not any(len(reconstruction.points) for reconstruction in maps.values()):
        raise RuntimeError("双目融合未产生有效点云")
    scores, region_size = score_maps(maps, reference) if compare else ({}, None)
    rows = []
    for mode, reconstruction in maps.items():
        file = "dense_map.ply" if mode == primary else f"dense_{mode}.ply"
        analyze.write_ply(out / file, reconstruction.points, reconstruction.gray)
        rows.append({
            "depth_mode": mode, "ply": file, "frames": len(stamps),
            "vertices": len(reconstruction.points), "matching_s": matching_s,
            "processing_s": reconstruction.processing_s,
            "candidate_points": reconstruction.candidate_points,
            "confirmed_points": reconstruction.confirmed_points,
            "reference_region_points": region_size, **scores.get(mode, {}),
        })
        print(f"  {mode}：{len(reconstruction.points):,} 点，使用 {len(stamps)} 对图像。", flush=True)
    with (out / "dense_input_frames.csv").open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(("image_stamp_ns",))
        writer.writerows((stamp,) for stamp in stamps)
    (out / "dense_metrics.json").write_text(json.dumps({
        "primary": primary, "settings": analyze.DENSE_SETTINGS, "edge_settings": EDGE_SETTINGS,
        "reference_stride": REFERENCE_STRIDE, "region_radius_m": REGION_RADIUS_M,
        "coverage_distance_m": COVERAGE_DISTANCE_M, "results": rows,
    }, indent=2) + "\n")
    plot_topdown(out, dataset, maps, poses[:, :3, 3] @ rotation.T + shift)
