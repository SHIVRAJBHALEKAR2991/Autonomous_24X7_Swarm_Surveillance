"""Real-time viewer for a Gazebo gpu_lidar PointCloudPacked topic.

Run with /usr/bin/python3 (not the conda/venv default) -- that's the only
interpreter on this machine with the gz-transport13 / gz-msgs10 bindings
installed (apt packages python3-gz-transport13, python3-gz-msgs10).
"""

import argparse
import threading

import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation

import gz.transport13 as transport
from gz.msgs10.pointcloud_packed_pb2 import PointCloudPacked

DEFAULT_TOPIC = "/drone_lidar/scan/points"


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


class LidarViewer:
    def __init__(self, topic: str):
        self.lock = threading.Lock()
        self.points = np.empty((0, 3), dtype=np.float32)

        self.node = transport.Node()
        if not self.node.subscribe(PointCloudPacked, topic, self._on_cloud):
            raise RuntimeError(f"Failed to subscribe to topic '{topic}'")
        print(f"Subscribed to {topic}")

    def _on_cloud(self, msg: PointCloudPacked):
        pts = parse_pointcloud(msg)
        with self.lock:
            self.points = pts

    def latest(self) -> np.ndarray:
        with self.lock:
            return self.points


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--topic", default=DEFAULT_TOPIC,
                         help=f"PointCloudPacked topic (default: {DEFAULT_TOPIC})")
    parser.add_argument("--range", type=float, default=25.0,
                         help="Axis half-range in meters (default: 25)")
    parser.add_argument("--interval", type=int, default=100,
                         help="Plot refresh interval in ms (default: 100)")
    args = parser.parse_args()

    viewer = LidarViewer(args.topic)

    fig = plt.figure()
    ax = fig.add_subplot(projection="3d")
    scatter = ax.scatter([], [], [], s=2, c=[], cmap="viridis")
    ax.set_xlim(-args.range, args.range)
    ax.set_ylim(-args.range, args.range)
    ax.set_zlim(-args.range, args.range)
    ax.set_xlabel("x")
    ax.set_ylabel("y")
    ax.set_zlabel("z")
    ax.set_title(args.topic)

    def update(_frame):
        pts = viewer.latest()
        if pts.shape[0] == 0:
            return scatter,
        scatter._offsets3d = (pts[:, 0], pts[:, 1], pts[:, 2])
        scatter.set_array(pts[:, 2])
        ax.set_title(f"{args.topic}  ({pts.shape[0]} pts)")
        return scatter,

    anim = FuncAnimation(fig, update, interval=args.interval, cache_frame_data=False)
    plt.show()


if __name__ == "__main__":
    main()
