#!/usr/bin/env python3
"""Render synchronized EuRoC feature observations and the VINS sparse map."""
import argparse
import csv
from pathlib import Path
import subprocess

import cv2
import numpy as np
from scipy.spatial.transform import Rotation, Slerp
import yaml

from analyze_euroc import ROOT, corrected_trajectory, read_vio

WIDTH, HEIGHT = 1280, 720
PLOT_LEFT, PLOT_TOP, PLOT_RIGHT, PLOT_BOTTOM = 528, 138, 1238, 605
IMAGE_WIDTH, IMAGE_HEIGHT = 406, 259
IMAGE_X = 54
IMAGE_TOPS = (137, 416)
BACKGROUND = (20, 16, 12)
PANEL = (29, 23, 17)
INK = (242, 238, 228)
MUTED = (174, 157, 141)
GRID = (61, 49, 38)
TRACK = (247, 219, 54)
TRAIL = (207, 123, 39)
NEW = (118, 202, 255)
POINT = (158, 131, 108)
VISIBLE_POINT = (89, 199, 255)
CAMERA = (157, 252, 152)


def write_text(canvas, value, x, y, size=.55, color=INK, bold=False):
    cv2.putText(canvas, value, (x, y), cv2.FONT_HERSHEY_SIMPLEX, size, color,
                2 if bold else 1, cv2.LINE_AA)


def line(canvas, first, second, color, width=1):
    cv2.line(canvas, tuple(first), tuple(second), color, width, cv2.LINE_AA)


def draw_label(canvas, value, position, color, size=.45):
    write_text(canvas, value, *position, size, BACKGROUND, True)
    write_text(canvas, value, *position, size, color)


def read_images(dataset, camera):
    directory = dataset / f'cam{camera}'
    with (directory / 'data.csv').open() as stream:
        return {int(stamp): directory / 'data' / filename
                for stamp, filename in csv.reader(stream) if not stamp.startswith('#')}


def read_tracks(path):
    records = np.loadtxt(path, delimiter=',', skiprows=1, ndmin=1,
                         dtype=[('stamp', 'i8'), ('id', 'i4'), ('cam', 'i1'),
                                ('u', 'f4'), ('v', 'f4')])
    frame_times, offsets = np.unique(records['stamp'], return_index=True)
    return records, frame_times, np.append(offsets, len(records))


def camera_poses(times, body, frame_times, body_from_camera):
    stamps = frame_times.astype(np.float64) * 1e-9
    relative_t = times - times[0]
    shifts = np.clip(stamps - times[0], relative_t[0], relative_t[-1])
    rotations = Slerp(relative_t, Rotation.from_matrix(body[:, :3, :3]))(shifts)
    positions = np.column_stack([np.interp(shifts, relative_t, v)
                                 for v in body[:, :3, 3].T])
    positions += rotations.apply(body_from_camera[:3, 3])
    orientations = rotations.as_matrix() @ body_from_camera[:3, :3]
    # Keep playback honest if a sequence starts uninitialized or has a pose gap.
    later = np.clip(np.searchsorted(times, stamps), 1, len(times) - 1)
    earlier = later - 1
    bracket = (times[earlier] <= stamps) & (stamps <= times[later])
    valid = ((np.minimum(np.abs(stamps - times[earlier]),
                         np.abs(stamps - times[later])) <= .055)
             | (bracket & (times[later] - times[earlier] <= .25)))
    valid &= stamps >= times[0] - .001
    return positions, orientations, valid


def read_landmarks(path, graph_t, delta):
    data = np.loadtxt(path, delimiter=',', skiprows=1, ndmin=1,
                      dtype=[('stamp', 'i8'), ('id', 'i4'), ('x', 'f8'),
                             ('y', 'f8'), ('z', 'f8')])
    stamps, group = np.unique(data['stamp'], return_inverse=True)
    t = np.clip(stamps * 1e-9, graph_t[0], graph_t[-1])
    if len(graph_t) == 1:
        correction = np.broadcast_to(delta[0, :3, :3], (len(t), 3, 3))
    else:
        correction = Slerp(graph_t - graph_t[0], Rotation.from_matrix(delta[:, :3, :3]))(
            t - graph_t[0]).as_matrix()
    translation = np.column_stack([np.interp(t, graph_t, part) for part in delta[:, :3, 3].T])
    xyz = np.column_stack([data[key] for key in 'xyz'])
    corrected = np.einsum('nij,nj->ni', correction[group], xyz) + translation[group]
    return data['stamp'], data['id'], corrected


class MapView:
    """An oblique orthographic view of the evolving point cloud in metric coordinates."""

    def __init__(self, positions, stamps, ids, landmarks):
        self.stamps = stamps
        self.ids = ids
        self.next_point = 0
        center = np.median(positions, axis=0)
        radius = max(5., np.linalg.norm(positions - center, axis=1).max() + 2.5)
        self.in_range = np.isfinite(landmarks).all(axis=1)
        self.in_range &= np.linalg.norm(landmarks - center, axis=1) <= radius

        azimuth, elevation = np.deg2rad([33., 34.])
        self.basis = np.array([[np.cos(azimuth), -np.sin(azimuth), 0.],
                               [np.sin(azimuth) * np.sin(elevation),
                                np.cos(azimuth) * np.sin(elevation), -np.cos(elevation)]])
        sample = np.concatenate((positions, landmarks[self.in_range]))
        coordinates = sample @ self.basis.T
        minimum, maximum = coordinates.min(axis=0), coordinates.max(axis=0)
        span = np.maximum(maximum - minimum, 1.)
        self.scale = min((PLOT_RIGHT - PLOT_LEFT - 70) / span[0],
                         (PLOT_BOTTOM - PLOT_TOP - 64) / span[1])
        center_pixel = np.array([(PLOT_LEFT + PLOT_RIGHT) / 2, (PLOT_TOP + PLOT_BOTTOM) / 2])
        self.shift = center_pixel - (minimum + maximum) * .5 * self.scale

        self.pixels = np.zeros((len(landmarks), 2), dtype=np.int32)
        self.pixels[self.in_range] = self.project(landmarks[self.in_range])
        self.point_for_id = np.full(int(ids.max()) + 1, -1, dtype='i4')
        self.displayed_points = 0
        self.grid_bounds = np.r_[np.floor(sample[:, :2].min(axis=0)),
                                 np.ceil(sample[:, :2].max(axis=0))].astype(int)
        self.floor = min(positions[:, 2].min() - .3, np.quantile(sample[:, 2], .02))

    def project(self, positions):
        return np.rint((positions @ self.basis.T) * self.scale + self.shift).astype('i4')

    def grid(self, canvas):
        xmin, ymin, xmax, ymax = self.grid_bounds
        z = self.floor
        # Clip floor grid to the plot so it never crosses the surrounding labels.
        grid_area = (PLOT_LEFT, PLOT_TOP, PLOT_RIGHT - PLOT_LEFT, PLOT_BOTTOM - PLOT_TOP)
        bounds = np.array([[xmin, ymin, z], [xmax, ymax, z]])
        for axis in range(2):
            for tick in range(int(bounds[0, axis]), int(bounds[1, axis]) + 1):
                segment = bounds.copy()
                segment[:, axis] = tick
                first, second = self.project(segment)
                visible, p0, p1 = cv2.clipLine(grid_area, tuple(first), tuple(second))
                if visible:
                    line(canvas, p0, p1, GRID)
        screen = np.array([PLOT_LEFT + 34, PLOT_BOTTOM - 35])
        for axis, name, color in zip(np.eye(3), 'XYZ',
                                     [(106, 129, 255), (125, 231, 142), (255, 180, 109)]):
            endpoint = screen + np.rint(self.basis @ axis * 26).astype('i4')
            line(canvas, screen, endpoint, color, 2)
            write_text(canvas, name, *(endpoint + [3, 1]), .4, color)
        write_text(canvas, 'Grid 1 m', PLOT_RIGHT - 81, PLOT_BOTTOM - 13, .44, MUTED)

    def draw_cloud(self, canvas, stamp, visible_ids):
        end = np.searchsorted(self.stamps, stamp + 1000, side='right')
        for index in range(self.next_point, end):
            if self.in_range[index]:
                self.point_for_id[self.ids[index]] = index
        self.next_point = end
        active = self.point_for_id[self.point_for_id >= 0]
        self.displayed_points = len(active)
        x, y = self.pixels[active].T
        canvas[y, x] = POINT
        canvas[y + 1, x] = POINT
        canvas[y, x + 1] = POINT
        mapped_visible = visible_ids[visible_ids < len(self.point_for_id)]
        indices = self.point_for_id[mapped_visible]
        for xy in self.pixels[indices[indices >= 0]]:
            cv2.circle(canvas, tuple(xy), 2, VISIBLE_POINT, -1, cv2.LINE_AA)

    def draw_pose(self, canvas, position, rotation):
        corners = np.array([[0, 0, 0], [-.15, -.10, .26], [.15, -.10, .26],
                            [.15, .10, .26], [-.15, .10, .26]])
        pixel = self.project(corners @ rotation.T + position)
        cv2.polylines(canvas, [pixel[1:]], True, CAMERA, 2, cv2.LINE_AA)
        for corner in pixel[1:]:
            line(canvas, pixel[0], corner, CAMERA, 2)
        cv2.circle(canvas, tuple(pixel[0]), 4, CAMERA, -1, cv2.LINE_AA)
        ahead = self.project(position + rotation[:, 2] * .43)
        cv2.arrowedLine(canvas, tuple(pixel[0]), tuple(ahead), CAMERA, 1, cv2.LINE_AA, tipLength=.28)


class FeatureView:
    def __init__(self):
        self.history = [{}, {}]

    def image(self, path, camera, tracks):
        gray = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
        if gray is None:
            raise RuntimeError(f'cannot read {path}')
        image = cv2.cvtColor(cv2.resize(gray, (IMAGE_WIDTH, IMAGE_HEIGHT), interpolation=cv2.INTER_AREA),
                             cv2.COLOR_GRAY2BGR)
        xy = np.column_stack((tracks['u'], tracks['v']))
        xy *= [IMAGE_WIDTH / gray.shape[1], IMAGE_HEIGHT / gray.shape[0]]
        xy = np.rint(xy).astype('i4')
        previous, active = self.history[camera], {}
        for feature_id, pixel in zip(tracks['id'], xy):
            past = previous.get(feature_id, ())
            active[feature_id] = (*past[-4:], pixel)
            if len(active[feature_id]) > 1:
                cv2.polylines(image, [np.asarray(active[feature_id])], False, TRAIL, 1, cv2.LINE_AA)
            cv2.circle(image, tuple(pixel), 3, BACKGROUND, -1, cv2.LINE_AA)
            cv2.circle(image, tuple(pixel), 2, TRACK if len(past) else NEW, -1, cv2.LINE_AA)
        self.history[camera] = active
        return image


def base_frame(sequence, view,graph_available=True):
    canvas = np.full((HEIGHT, WIDTH, 3), BACKGROUND, dtype=np.uint8)
    canvas[80:696, 24:490] = PANEL
    canvas[80:696, 508:1256] = PANEL
    write_text(canvas, sequence, 24, 42, 1.07, INK, True)
    write_text(canvas, 'EuRoC  /  VINS-Fusion  /  Stereo + IMU', 26, 66, .51, MUTED)
    write_text(canvas, 'Stereo feature tracks', 42, 107, .65, INK, True)
    write_text(canvas, 'Sparse map and camera pose', 530, 108, .72, INK, True)
    write_text(canvas, ('Final pose graph   /   landmarks revealed in time order' if graph_available else
                       'Raw VIO   /   no pose graph for this short clip'), 530, 130, .46, MUTED)
    for camera, y in enumerate(IMAGE_TOPS):
        write_text(canvas, f'cam{camera}', IMAGE_X, y - 5, .51, MUTED)
    cv2.circle(canvas, (54, 686), 3, TRACK, -1, cv2.LINE_AA)
    write_text(canvas, 'Tracked feature + short trail', 64, 691, .39, INK)
    cv2.circle(canvas, (313, 686), 3, NEW, -1, cv2.LINE_AA)
    write_text(canvas, 'New observation', 323, 691, .39, INK)
    view.grid(canvas)
    line(canvas, (531, 614), (1233, 614), GRID)
    for x, color, label in [(534, POINT, 'Sparse landmark'), (710, VISIBLE_POINT, 'Seen in cam0'),
                            (882, TRAIL, 'Camera path'), (1048, CAMERA, 'cam0 pose')]:
        cv2.circle(canvas, (x + 6, 636), 3, color, -1, cv2.LINE_AA)
        write_text(canvas, label, x + 17, 642, .47, INK)
    return canvas


def open_encoder(path, fps):
    # GStreamer's system encoder supports H.264 even when Python OpenCV has only mp4v.
    return subprocess.Popen(
        ['gst-launch-1.0', '-q', 'fdsrc', 'fd=0', '!', 'rawvideoparse', 'format=bgr',
         f'width={WIDTH}', f'height={HEIGHT}', f'framerate={fps}/1', '!', 'videoconvert',
         '!', 'video/x-raw,format=I420', '!', 'x264enc', 'speed-preset=veryfast',
         'threads=1', 'pass=qual', 'quantizer=22', f'key-int-max={fps * 2}',
         '!', 'h264parse', '!', 'mp4mux', 'faststart=true', '!', 'filesink', f'location={path}'],
        stdin=subprocess.PIPE)


def render(sequence, run, output):
    dataset = ROOT / sequence / 'mav0'
    cam = yaml.safe_load((dataset / 'cam0/sensor.yaml').read_text())
    fps = cam['rate_hz']
    files = [read_images(dataset, camera) for camera in (0, 1)]
    metadata = dict(row.split('=', 1) for row in (run / 'input.txt').read_text().splitlines())
    start, finish = int(metadata['begin_ns']), int(metadata['end_ns'])
    frame_times = np.array(sorted(stamp for stamp in files[0].keys() & files[1].keys()
                                  if start <= stamp <= finish), dtype='i8')
    tracks, track_times, track_offsets = read_tracks(run / 'feature_tracks.csv')
    if len(frame_times) != int(metadata['pairs']) or not np.isin(track_times, frame_times).all():
        raise RuntimeError('recorded features and image pairs do not match')
    periods = np.rint((frame_times - start) * (fps / 1e9)).astype('i8')
    if np.any(np.diff(periods) <= 0):
        raise RuntimeError('camera timestamps cannot be represented at the nominal frame rate')
    t, raw = read_vio(run / 'vio.csv')
    body, graph_t, delta, loop_count = corrected_trajectory(t, raw, run / 'pose_graph/pose_graph.txt')
    positions, rotation, valid = camera_poses(t, body, frame_times, np.array(cam['T_BS']['data']).reshape(4, 4))
    stamps, ids, xyz = read_landmarks(run / 'landmarks.csv', graph_t, delta)
    view = MapView(positions[valid], stamps, ids, xyz)
    path_xy = view.project(positions)
    graph=run/'pose_graph/pose_graph.txt'
    fixed = base_frame(sequence, view,graph.is_file() and graph.stat().st_size>0)
    features = FeatureView()

    temporary = output.with_suffix('.partial.mp4')
    encoder = open_encoder(temporary, fps)
    track_row = 0
    previous = None
    try:
        for i, stamp in enumerate(frame_times):
            if track_row < len(track_times) and track_times[track_row] == stamp:
                observations = tracks[track_offsets[track_row]:track_offsets[track_row + 1]]
                track_row += 1
            else:
                observations = tracks[:0]
            canvas = fixed.copy()
            for camera, y in enumerate(IMAGE_TOPS):
                camera_tracks = observations[observations['cam'] == camera]
                image = features.image(files[camera][stamp], camera, camera_tracks)
                canvas[y:y + IMAGE_HEIGHT, IMAGE_X:IMAGE_X + IMAGE_WIDTH] = image
                write_text(canvas, f'{len(camera_tracks):3d} features', 356, y - 5, .46, INK)
            visible = observations['id'][observations['cam'] == 0]
            view.draw_cloud(canvas, stamp, visible)
            path = path_xy[:i + 1]
            valid_path = valid[:i + 1]
            gaps = np.r_[True, np.diff(valid_path), True]
            boundaries = np.flatnonzero(gaps)
            for a, b in zip(boundaries[:-1], boundaries[1:]):
                if valid_path[a] and b - a > 1:
                    cv2.polylines(canvas, [path[a:b]], False, TRAIL, 2, cv2.LINE_AA)
            if valid[i]:
                view.draw_pose(canvas, positions[i], rotation[i])
                x, y, z = positions[i]
                position = f'cam0 (m)   X {x:+.2f}   Y {y:+.2f}   Z {z:+.2f}'
            else:
                position = 'Camera pose unavailable'
            write_text(canvas, position, 532, 677, .53, INK)
            write_text(canvas, f'{view.displayed_points:,} displayed points', 1020, 677, .51, MUTED)
            elapsed = (int(stamp) - start) * 1e-9
            total = (finish - start) * 1e-9
            write_text(canvas, f'{elapsed:6.1f} s  /  {total:.1f} s', 1027, 47, .67, INK, True)
            line(canvas, (24, 708), (1255, 708), GRID, 2)
            if total > 0:
                line(canvas, (24, 708), (24 + round(1231 * elapsed / total), 708), TRACK, 2)
            if i:
                for _ in range(periods[i] - periods[i - 1] - 1):
                    encoder.stdin.write(previous)
            previous = canvas.tobytes()
            encoder.stdin.write(previous)
        encoder.stdin.close()
        if encoder.wait() != 0:
            raise RuntimeError('H.264 encoder failed')
        temporary.replace(output)
    except BaseException:
        encoder.kill()
        encoder.wait()
        temporary.unlink(missing_ok=True)
        raise
    print(f'{sequence}: {len(frame_times)} synchronized pairs, {loop_count} loop edges, '
          f'{track_row} feature frames, {view.displayed_points} displayed landmarks -> {output}')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('sequence', choices=['V1_01_easy', 'V1_02_medium', 'V1_03_difficult'])
    parser.add_argument('run', type=Path, help='directory containing VINS and feature logs')
    parser.add_argument('output', type=Path, help='destination MP4 path')
    args = parser.parse_args()
    cv2.setNumThreads(1)
    render(args.sequence, args.run, args.output)
