"""Sixteen downward-facing reflectance channels on the flat arena."""

import math
import numpy as np
from PIL import Image

class ReflectanceFloor:
    def __init__(self, texture, floor_width=3.3, floor_height=4.4):
        with Image.open(texture) as image:
            rgb = np.asarray(image.convert("RGB"), dtype=np.float32)
        gray = rgb.mean(axis=2) / 255.0
        self.rho = 0.08 + 0.77 * gray
        red = (rgb[:, :, 0] > rgb[:, :, 1] + 35) & (rgb[:, :, 0] > rgb[:, :, 2] + 35)
        self.rho[red] = 0.66
        self.height, self.width = self.rho.shape
        self.floor_width = float(floor_width)
        self.floor_height = float(floor_height)

    def _sample(self, xy):
        cols = (xy[..., 0] + self.floor_width / 2.0) * self.width / self.floor_width
        rows = (self.floor_height / 2.0 - xy[..., 1]) * self.height / self.floor_height
        inside = (cols >= 0.0) & (cols < self.width) & (rows >= 0.0) & (rows < self.height)
        i = np.clip(cols.astype(int), 0, self.width - 1)
        j = np.clip(rows.astype(int), 0, self.height - 1)
        return self.rho[j, i], inside

    def read(self, position, rotation):
        down = -rotation[:, 2]
        origins = CHANNEL_ORIGINS @ rotation.T + position
        if down[2] >= -0.25:
            return np.zeros((2, CHANNEL_COUNT)), np.zeros(CHANNEL_COUNT, dtype=bool)
        gap = -origins[:, 2] / down[2]
        hits = origins + gap[:, None] * down
        footprint = hits[:, None, :2] + PATCH_OFFSETS[None, :, :]
        samples, inside = self._sample(footprint)
        valid = (gap >= 0.001) & (gap <= 0.015) & inside.all(axis=1)
        gain = np.minimum(1.0, (0.0035 / np.maximum(gap, 0.001)) ** 2) * -down[2]
        reflectance = samples.mean(axis=1)
        normalized = np.clip((reflectance - 0.08) / 0.77, 0.0, 1.0)
        signal = np.stack((normalized, reflectance * gain))
        signal[:, ~valid] = 0.0
        return signal, valid

CHANNEL_ORIGINS = np.array([
    (0.083, 0.0813, -0.007),
    (0.0998, 0.0794, -0.007),
    (0.1162, 0.0749, -0.007),
    (0.1308, 0.0664, -0.007),
    (0.1443, 0.0561, -0.007),
    (0.151, 0.0414, -0.007),
    (0.1512, 0.0245, -0.007),
    (0.1514, 0.0075, -0.007),
    (0.1514, -0.0075, -0.007),
    (0.1512, -0.0245, -0.007),
    (0.151, -0.0414, -0.007),
    (0.1443, -0.0561, -0.007),
    (0.1308, -0.0664, -0.007),
    (0.1162, -0.0749, -0.007),
    (0.0998, -0.0794, -0.007),
    (0.083, -0.0813, -0.007),
])

CHANNEL_COUNT = len(CHANNEL_ORIGINS)
CHANNEL_Y = CHANNEL_ORIGINS[:, 1]
HALF_SPAN = float(np.max(np.abs(CHANNEL_Y)))
PATCH_OFFSETS = np.array([(x, y) for x in (-0.0015, 0.0, 0.0015) for y in (-0.0015, 0.0, 0.0015)])


def locate_line(values, valid, mode, threshold):
    if not np.any(valid):
        return math.nan, "out_of_range"
    strength = values if mode == "bright" else 1.0 - values
    indices = np.flatnonzero(valid & (strength >= threshold))
    if not len(indices):
        return math.nan, "lost"
    if len(indices) >= CHANNEL_COUNT // 2 or np.any(np.diff(indices) > 1):
        return math.nan, "ambiguous"
    position = np.average(CHANNEL_Y[indices], weights=strength[indices])
    return float(position), "tracking"


def extract_clusters(values, valid, mode="dark", threshold=0.5, prev_mask=None,
                     low_thresh=0.44, high_thresh=0.55):
    
    values = np.asarray(values, dtype=float)
    valid = np.asarray(valid, dtype=bool)
    if not np.any(valid):
        return [], np.zeros(CHANNEL_COUNT, dtype=bool)

    strength = values if mode == "bright" else 1.0 - values
    if prev_mask is not None and len(prev_mask) == CHANNEL_COUNT:
        thresh = np.where(prev_mask, low_thresh, high_thresh)
        mask = valid & (strength >= thresh)
    else:
        mask = valid & (strength >= threshold)

    active = np.flatnonzero(mask)
    if not len(active):
        return [], mask

    splits = np.where(np.diff(active) > 1)[0] + 1
    groups = np.split(active, splits)
    clusters = []
    for grp in groups:
        w = strength[grp]
        w_sum = float(w.sum())
        y_pos = float(np.average(CHANNEL_Y[grp], weights=w)) if w_sum > 1e-6 else float(CHANNEL_Y[grp].mean())
        clusters.append({
            "start": int(grp[0]),
            "end": int(grp[-1]),
            "width": int(len(grp)),
            "y": y_pos,
            "weight": w_sum,
        })
    return clusters, mask


def classify_pattern(values, valid, clusters, mode="dark"):
    values = np.asarray(values, dtype=float)
    valid = np.asarray(valid, dtype=bool)
    if not np.any(valid):
        return "OUT_OF_RANGE"

    dark_count = int(np.count_nonzero(valid & ((1.0 - values) >= 0.55)))
    if mode == "dark" and dark_count >= 10:
        return "INVERTED_BOX"

    if not clusters:
        return "LOST"

    active_total = sum(c["width"] for c in clusters)
    left_wing = any(c["start"] <= 3 for c in clusters)
    right_wing = any(c["end"] >= CHANNEL_COUNT - 4 for c in clusters)
    center_hit = any(c["start"] <= 10 and c["end"] >= 5 for c in clusters)

    if active_total >= 7 or (left_wing and right_wing):
        return "T_OR_CROSS"
    if len(clusters) >= 2:
        # Two distinct branches visible on the 16-IR bar
        if left_wing and not right_wing:
            return "LEFT_BRANCH"
        if right_wing and not left_wing:
            return "RIGHT_BRANCH"
        return "T_OR_CROSS"

    # Single contiguous cluster
    c = clusters[0]
    if c["width"] >= 5:
        if c["start"] <= 3 and c["end"] >= 12:
            return "T_OR_CROSS"
        if c["start"] <= 3 and center_hit:
            return "LEFT_BRANCH"
        if c["end"] >= CHANNEL_COUNT - 4 and center_hit:
            return "RIGHT_BRANCH"
    return "TRACKING"


def select_line_position(clusters, bias="center", prev_y=0.0):
    """Pick a line centroid (metres, + = left) from detected IR clusters."""
    if not clusters:
        return math.nan
    if len(clusters) == 1:
        return clusters[0]["y"]
    if bias == "left":
        return max(clusters, key=lambda c: c["y"])["y"]
    if bias == "right":
        return min(clusters, key=lambda c: c["y"])["y"]
    return min(clusters, key=lambda c: abs(c["y"] - prev_y))["y"]


def rotation_matrix(w, x, y, z):
    quaternion = np.array([w, x, y, z], dtype=float)
    norm = np.linalg.norm(quaternion)
    if not np.isfinite(norm) or norm < 1e-8:
        return None
    w, x, y, z = quaternion / norm
    return np.array([
        [1 - 2*(y*y + z*z), 2*(x*y - w*z), 2*(x*z + w*y)],
        [2*(x*y + w*z), 1 - 2*(x*x + z*z), 2*(y*z - w*x)],
        [2*(x*z - w*y), 2*(y*z + w*x), 1 - 2*(x*x + y*y)],
    ])
