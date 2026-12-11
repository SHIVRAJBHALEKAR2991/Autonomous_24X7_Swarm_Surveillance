"""Lidar point-cloud parsing and the reactive local obstacle-avoidance planner."""

import threading

import numpy as np
from gz.msgs10.pointcloud_packed_pb2 import PointCloudPacked

N_SECTORS = 72
SECTOR_DEG = 360.0 / N_SECTORS
LIDAR_MAX_RANGE_M = 25.0
NO_RETURN_M = 9999.0


def parse_pointcloud(msg: PointCloudPacked) -> np.ndarray:
    offsets = {f.name: f.offset for f in msg.field}
    if not {"x", "y", "z"} <= offsets.keys():
        return np.empty((0, 3), dtype=np.float32)
    point_step = msg.point_step
    n_points = len(msg.data) // point_step if point_step else 0
    if n_points == 0:
        return np.empty((0, 3), dtype=np.float32)
    rows = np.frombuffer(msg.data, dtype=np.uint8).reshape(n_points, point_step)
    xyz = np.stack([
        rows[:, offsets[a]:offsets[a] + 4].copy().view(np.float32).ravel()
        for a in ("x", "y", "z")
    ], axis=1)
    return xyz[np.isfinite(xyz).all(axis=1)]


class LidarSectors:
    """Per-sector minimum range (m), indexed by body-frame compass bearing
    (0 = ahead, clockwise-positive), plus the raw point cloud."""

    def __init__(self):
        self._lock = threading.Lock()
        self._distances = np.full(N_SECTORS, NO_RETURN_M, dtype=np.float32)
        self._points = np.empty((0, 3), dtype=np.float32)

    def on_cloud(self, msg: PointCloudPacked):
        points = parse_pointcloud(msg)
        distances = np.full(N_SECTORS, NO_RETURN_M, dtype=np.float32)
        if points.shape[0] > 0:
            x, y = points[:, 0], points[:, 1]
            ranges = np.hypot(x, y)
            # Gazebo's link frame is FLU (y = left); sector indexing here is
            # clockwise/compass-style (y = right), so flip y's sign.
            azimuth = (-np.degrees(np.arctan2(y, x))) % 360.0
            sector_idx = (azimuth / SECTOR_DEG).astype(int) % N_SECTORS
            in_range = ranges <= LIDAR_MAX_RANGE_M
            for sector, rng in zip(sector_idx[in_range], ranges[in_range]):
                if rng < distances[sector]:
                    distances[sector] = rng
        with self._lock:
            self._distances = distances
            self._points = points

    def get(self) -> np.ndarray:
        with self._lock:
            return self._distances.copy()

    def get_points(self) -> np.ndarray:
        with self._lock:
            return self._points.copy()


def choose_heading(sectors_m: np.ndarray, desired_bearing_deg: float,
                    safety_distance_m: float, clearance_halfwidth_deg: float):
    """Return the body-relative bearing (deg) to actually fly this cycle,
    or None if boxed in on every side."""
    half_w = max(1, round(clearance_halfwidth_deg / SECTOR_DEG))

    def clear(center_idx):
        for k in range(-half_w, half_w + 1):
            if sectors_m[(center_idx + k) % N_SECTORS] < safety_distance_m:
                return False
        return True

    idx0 = round(desired_bearing_deg / SECTOR_DEG) % N_SECTORS
    if clear(idx0):
        return desired_bearing_deg

    for offset in range(1, N_SECTORS // 2):
        for sign in (1, -1):
            idx = (idx0 + sign * offset) % N_SECTORS
            if clear(idx):
                return (idx * SECTOR_DEG) % 360.0
    return None
