"""Verify uncertain rectified stereo depths against recent EuRoC views."""
from collections import deque

import numpy as np


EDGE_SETTINGS = {
    "neighbor_tolerance_px": 1.0,
    "candidate_depth_sensitivity_m": 0.10,
    "min_lateral_m": 0.08,
    "min_depth_gate_m": 0.05,
    "max_depth_gate_m": 0.15,
    "recent_views": 8,
}


def local_support(disparity, u, v):
    """Return whether the sampled pixel has a smooth patch or connected support."""
    height, width = disparity.shape
    inside = (u >= 1) & (u < width - 1) & (v >= 1) & (v < height - 1)
    smooth = inside.copy()
    connected = np.zeros(u.shape, dtype=np.uint8)
    x = np.clip(u, 1, width - 2)
    y = np.clip(v, 1, height - 2)
    center = disparity[y, x]
    for dy, dx in ((0, -1), (0, 1), (-1, 0), (1, 0),
                   (-1, -1), (-1, 1), (1, -1), (1, 1)):
        neighbor = disparity[y + dy, x + dx]
        matches = (neighbor > 0.5) & (np.abs(neighbor - center) <= EDGE_SETTINGS["neighbor_tolerance_px"])
        smooth &= matches
        if dx == 0 or dy == 0:
            connected += matches
    return smooth, inside & (connected >= 2)


class DepthConfirmation:
    def __init__(self, projection, fx_baseline, min_depth, max_depth):
        self.fx, self.fy = projection[0, 0], projection[1, 1]
        self.cx, self.cy = projection[:2, 2]
        self.fx_baseline = fx_baseline
        self.min_depth, self.max_depth = min_depth, max_depth
        self.views = deque(maxlen=EDGE_SETTINGS["recent_views"])

    def filter(self, cloud, disparity, reverse, u, v, world_from_rectified):
        smooth, supported = local_support(disparity, u, v)
        sensitivity = 0.5 * cloud[:, 2] ** 2 / self.fx_baseline
        keep = smooth & (sensitivity <= EDGE_SETTINGS["candidate_depth_sensitivity_m"])
        candidates = (smooth | supported) & ~keep
        # At different depths, the same pixel uncertainty has a different effect
        # on range. A candidate still needs a second geometrically distinct view.
        remaining = np.flatnonzero(candidates)
        for reference_from_world, old_disparity, old_reverse in reversed(self.views):
            if not len(remaining):
                break
            relative = reference_from_world @ world_from_rectified
            camera_center = relative[:3, 3]
            if np.linalg.norm(camera_center) < EDGE_SETTINGS["min_lateral_m"]:
                continue
            xyz = cloud[remaining] @ relative[:3, :3].T + camera_center
            matched = self.supports(xyz, camera_center, old_disparity, old_reverse)
            keep[remaining[matched]] = True
            remaining = remaining[~matched]
        self.views.append((np.linalg.inv(world_from_rectified), disparity, reverse))
        return keep, int(candidates.sum()), int(candidates.sum() - len(remaining))

    def supports(self, xyz, camera_center, disparity, reverse):
        lateral = np.sum(np.cross(xyz, camera_center) ** 2, axis=1)
        good = ((lateral >= EDGE_SETTINGS["min_lateral_m"] ** 2 * np.sum(xyz ** 2, axis=1)) &
                (xyz[:, 2] >= self.min_depth) & (xyz[:, 2] <= self.max_depth))
        indices = np.flatnonzero(good)
        points = xyz[indices]
        z = points[:, 2]
        u = np.rint(self.fx * points[:, 0] / z + self.cx).astype(int)
        v = np.rint(self.fy * points[:, 1] / z + self.cy).astype(int)
        height, width = disparity.shape
        visible = (u >= 1) & (u < width - 1) & (v >= 1) & (v < height - 1)
        u, v, z = u[visible], v[visible], z[visible]
        indices = indices[visible]
        d = disparity[v, u]
        right_u = np.rint(u - d).astype(int)
        rev = reverse[v, np.clip(right_u, 0, width - 1)]
        smooth, supported = local_support(disparity, u, v)
        valid = ((right_u >= 0) & (right_u < width) & (d > 0.5) &
                 (rev > 0.5) & (np.abs(rev - d) <= 1) & (smooth | supported))
        measured = self.fx_baseline / d[valid]
        gate = np.clip(0.5 * measured ** 2 / self.fx_baseline,
                       EDGE_SETTINGS["min_depth_gate_m"], EDGE_SETTINGS["max_depth_gate_m"])
        compatible = ((measured >= self.min_depth) & (measured <= self.max_depth) &
                      (np.abs(measured - z[valid]) <= gate))
        result = np.zeros(len(xyz), dtype=bool)
        result[indices[valid][compatible]] = True
        return result
