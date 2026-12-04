#!/usr/bin/env python3
"""Build ch13 TSDF meshes from saved EuRoC body trajectories."""
import argparse
from bisect import bisect_left
import json
import csv
import os
from pathlib import Path
import subprocess
import tempfile
import time

BASE = Path(__file__).resolve().parent
PROJECT = Path(os.environ.get('CH13_PROJECT', str(BASE.parents[1])))
SEQUENCES = ('V1_01_easy', 'V1_02_medium', 'V1_03_difficult')
FRAME_SPACING = .30


def compile_mapper(binary):
    library_dir = PROJECT / 'ros2_install/myslam/lib'
    subprocess.run([
        'c++', '-std=c++14', '-O2', '-Wall', '-Wextra', '-pthread',
        '-I', str(PROJECT / 'include'), '-isystem', '/usr/include/eigen3',
        '-isystem', '/usr/include/opencv4', '-isystem', '/opt/ros/humble/include',
        str(BASE / 'fuse_vins_tsdf.cpp'), '-L', str(library_dir),
        f'-Wl,-rpath,{library_dir}', '-lmyslam', '-lopencv_calib3d', '-lopencv_core',
        '-lglog', '-lfmt', '-o', str(binary),
    ], check=True)


def prepare_input(dataset, trajectory, temporary):
    """Expose only the stereo pairs used for fusion to the existing Dataset loader."""
    cameras = []
    for name in ('cam0', 'cam1'):
        with (dataset / name / 'data.csv').open(newline='') as stream:
            cameras.append({int(row[0]): row[1] for row in csv.reader(stream)
                            if row and not row[0].startswith('#')})
    common = sorted(cameras[0].keys() & cameras[1].keys())
    selected_poses, selected_stamps = [], []
    last = float('-inf')
    for line in trajectory.read_text().splitlines():
        line = line.strip()
        if not line or line.startswith('#'):
            continue
        stamp = float(line.split(maxsplit=1)[0])
        if stamp - last < FRAME_SPACING - .0001:
            continue
        ns = round(stamp * 1e9)
        i = bisect_left(common, ns)
        closest = min(common[max(0, i - 1):i + 1], key=lambda value: abs(value - ns),
                      default=None)
        if closest is None or abs(closest - ns) > 1_000_000:
            raise ValueError(f'no stereo pair at trajectory timestamp {stamp:.9f}')
        selected_poses.append(line)
        selected_stamps.append(closest)
        last = stamp
    if len(selected_poses) < 2:
        raise ValueError(f'trajectory too short: {trajectory}')

    pairs = temporary / 'mav0'
    for index, files in enumerate(cameras):
        directory = pairs / f'cam{index}'
        directory.mkdir(parents=True)
        (directory / 'sensor.yaml').symlink_to(dataset / f'cam{index}/sensor.yaml')
        (directory / 'data').symlink_to(dataset / f'cam{index}/data', target_is_directory=True)
        with (directory / 'data.csv').open('w', newline='') as stream:
            writer = csv.writer(stream, lineterminator='\n')
            writer.writerows((stamp, files[stamp]) for stamp in selected_stamps)
    poses = temporary / 'selected.tum'
    poses.write_text('\n'.join(selected_poses) + '\n')
    return pairs, poses


def build_mesh(binary, sequence, trajectory, directory):
    directory.mkdir(parents=True, exist_ok=True)
    start = time.monotonic()
    with tempfile.TemporaryDirectory(prefix='.fusion-', dir=directory) as temporary:
        temporary = Path(temporary)
        mesh = temporary / 'dense_mesh.ply'
        pairs, poses = prepare_input(PROJECT / sequence / 'mav0', trajectory, temporary)
        subprocess.run([str(binary), str(PROJECT / 'config/euroc_headless.yaml'),
                        str(pairs), str(poses), str(mesh)], check=True)
        report = mesh.with_suffix('.ply.stats.txt')
        metrics = dict(line.split('=', 1) for line in report.read_text().splitlines())
        if (metrics['mode'] != 'tsdf' or int(metrics['triangles']) <= 0 or
                int(metrics['processed_keyframes']) != int(metrics['available_keyframes'])):
            raise RuntimeError(f'{sequence}: incomplete TSDF run')
        if (int(metrics['rejected_capacity']) or
                int(metrics['raw_triangles']) >= int(metrics['triangle_limit'])):
            raise RuntimeError(f'{sequence}: TSDF reached a configured capacity limit')
        with mesh.open() as stream:
            header = []
            for line in stream:
                if line.strip() == 'end_header':
                    break
                header.append(line.rstrip())
            if f"element face {metrics['triangles']}" not in header:
                raise RuntimeError(f'{sequence}: PLY and TSDF report disagree')
        destination = directory / mesh.name
        with report.open('a') as stream:
            stream.write(f'trajectory={trajectory}\nframe_spacing_s={FRAME_SPACING}\n'
                         'voxel_size_m=0.05\n')
        mesh.replace(destination)
        report.replace(directory / report.name)
    print(f"{sequence}: {metrics['processed_keyframes']} stereo pairs, "
          f"{int(metrics['triangles']):,} triangles, {time.monotonic() - start:.1f}s\n"
          f"  {destination}", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('sequence', nargs='?', choices=('all', *SEQUENCES), default='all')
    parser.add_argument('--run-root', type=Path, required=True,
                        help='EuRoC VINS-Fusion or ORB-SLAM3 run directory')
    parser.add_argument('--mode', choices=('imu', 'stereo'), default='imu',
                        help='ORB mode. VINS runs use their stereo-IMU trajectory.')
    args = parser.parse_args()
    root = args.run_root.resolve()
    manifest = root / 'manifest.json'
    kind = json.loads(manifest.read_text()).get('kind') if manifest.is_file() else None
    using_orb = kind == 'orb'
    if not using_orb and args.mode != 'imu':
        parser.error('--mode stereo requires an ORB-SLAM3 result directory')
    if using_orb and (root / '.active').exists():
        parser.error(f'ORB 回放仍在运行：{root}')

    sequence_names = SEQUENCES if args.sequence == 'all' else (args.sequence,)
    jobs = []
    for name in sequence_names:
        output = root / 'tsdf' / name
        if using_orb:
            trajectory = root / name / args.mode / 'trajectory_body_final.tum'
            output = output / args.mode
        else:
            trajectory = root / name / 'imu' / 'trajectory_body_loop.tum'
        if not trajectory.is_file():
            if using_orb and args.sequence == 'all':
                continue
            parser.error(f'缺少机体轨迹：{trajectory}')
        jobs.append((name, trajectory, output))
    if not jobs:
        parser.error(f'该目录中没有 {args.mode} 模式的 ORB 机体轨迹：{root}')

    with tempfile.TemporaryDirectory(prefix='.tsdf-build-', dir=root) as temporary:
        binary = Path(temporary) / 'fuse_euroc_tsdf'
        compile_mapper(binary)
        for name, trajectory, output in jobs:
            build_mesh(binary, name, trajectory, output)


if __name__ == '__main__':
    main()
