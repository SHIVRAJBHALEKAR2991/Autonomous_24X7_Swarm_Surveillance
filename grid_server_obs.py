"""grid_server.py + lidar-based obstacle avoidance for the single-drone case.

Run exactly like grid_server.py: `python grid_server_obs.py 1`

grid_server's mission loop already navigates by continuously streaming
GUIDED position targets (send_pos -> SET_POSITION_TARGET_GLOBAL_INT), so
ArduCopter's own Object Avoidance (OA_TYPE=BendyRuler) can transparently
reroute those targets around obstacles -- nothing in the mission loop
itself needs to change. This file only adds:

  1. A bridge that reads the drone's gpu_lidar point cloud from Gazebo
     (/drone_lidar/scan/points) and republishes it as the 72-sector
     OBSTACLE_DISTANCE MAVLink message ArduCopter's proximity library
     expects. Data is only forwarded while the drone's current GPS
     position is inside the loaded geofence polygon (state['poly'] from
     grid_server's /load_fence) -- outside it, PRX1 goes stale/NoData,
     which is intentional (avoidance is scoped to the mission area).
  2. The OA / proximity parameters needed for the autopilot to actually
     use that data.

PRX1_TYPE historically requires an autopilot reboot to take effect (the
proximity backend is instantiated at boot). If avoidance doesn't engage
on first run, reboot the SITL instance once params are set and rerun.

Needs gz.transport13 / gz.msgs10 (system dist-packages, e.g. via a venv
created with --system-site-packages) in addition to grid_server's own
dependencies.
"""

import os
os.environ.setdefault('MAVLINK20', '1')

import threading
import time

import numpy as np
from pymavlink import mavutil

import gz.transport13 as transport
from gz.msgs10.pointcloud_packed_pb2 import PointCloudPacked

import grid_server as gs

LIDAR_TOPIC = "/drone_lidar/scan/points"
# Dedicated link for the lidar bridge -- deliberately NOT gs.mav['d1'], which
# grid_server's own mav_thread() reads from continuously on another thread;
# sharing that connection let obstacle_distance_send() fail silently (the
# gz-transport callback wrapper swallows Python exceptions raised inside it).
LIDAR_BRIDGE_CONNECTION = 'tcp:127.0.0.1:5762'
N_SECTORS = 72
SECTOR_DEG = 360.0 / N_SECTORS
OA_MIN_RANGE_CM = 10     # matches the lidar's <range><min> of 0.1m
OA_MAX_RANGE_CM = 2500   # matches the lidar's <range><max> of 25m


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


def to_sectors(points: np.ndarray) -> np.ndarray:
    """Flatten an (N,3) lidar-frame cloud into 72 OBSTACLE_DISTANCE sectors (cm)."""
    distances = np.full(N_SECTORS, 65535, dtype=np.uint16)
    if points.shape[0] == 0:
        return distances

    x, y = points[:, 0], points[:, 1]
    ranges_cm = np.hypot(x, y) * 100.0

    # Gazebo's link frame here is FLU (y = left); OBSTACLE_DISTANCE sectors
    # are indexed clockwise like a compass bearing (FRD, y = right), so the
    # y sign has to flip before computing azimuth.
    azimuth_deg = (-np.degrees(np.arctan2(y, x))) % 360.0
    sector_idx = (azimuth_deg / SECTOR_DEG).astype(int) % N_SECTORS

    in_range = (ranges_cm >= OA_MIN_RANGE_CM) & (ranges_cm <= OA_MAX_RANGE_CM)
    for sector, rng in zip(sector_idx[in_range], ranges_cm[in_range]):
        if rng < distances[sector]:
            distances[sector] = int(rng)
    return distances


def configure_oa_params(drone):
    for name, value in [
        ('PRX1_TYPE', 2),       # MAVLink proximity backend
        ('OA_TYPE', 1),         # BendyRuler path planning
        ('OA_BR_LOOKAHEAD', 15),
        ('AVOID_ENABLE', 3),    # fence + proximity simple avoidance
    ]:
        drone.param_set_send(name, float(value))
    print("OA/proximity params sent (PRX1_TYPE may need an autopilot reboot to take effect)")


def drone_in_geofence(drone_name='drone1'):
    poly = gs.state.get('poly')
    pos = gs.drones.get(drone_name)
    if not poly or not pos:
        return False
    return gs.pip(pos[0], pos[1], poly)


def start_lidar_bridge():
    link = mavutil.mavlink_connection(LIDAR_BRIDGE_CONNECTION, source_system=243)
    link.wait_heartbeat(timeout=10)
    print(f"Lidar bridge connected to FC on {LIDAR_BRIDGE_CONNECTION}")

    node = transport.Node()
    was_inside = [False]

    def on_cloud(msg):
        try:
            inside = drone_in_geofence()
            if inside != was_inside[0]:
                print(f"Lidar avoidance {'ENABLED (inside geofence)' if inside else 'DISABLED (outside geofence)'}")
                was_inside[0] = inside

            # Keep sending continuously either way -- PRX1 needs a message at
            # least every 500ms or it goes stale/NoData, which blocks arming.
            # Outside the fence we report "no obstacles anywhere" instead of
            # real lidar data, so BendyRuler stays inert until the mission
            # area is actually entered.
            if inside:
                distances = to_sectors(parse_pointcloud(msg))
            else:
                distances = np.full(N_SECTORS, 65535, dtype=np.uint16)
            link.mav.obstacle_distance_send(
                int(time.time() * 1e6),
                mavutil.mavlink.MAV_DISTANCE_SENSOR_LASER,
                distances.tolist(),
                0,
                OA_MIN_RANGE_CM,
                OA_MAX_RANGE_CM,
                increment_f=SECTOR_DEG,
                frame=mavutil.mavlink.MAV_FRAME_BODY_FRD)
        except Exception:
            import traceback
            traceback.print_exc()

    if not node.subscribe(PointCloudPacked, LIDAR_TOPIC, on_cloud):
        raise RuntimeError(f"Failed to subscribe to {LIDAR_TOPIC}")
    print(f"Lidar bridge subscribed to {LIDAR_TOPIC}")
    return node, link   # keep both referenced so they aren't garbage-collected


def wait_for_drone_then_bridge():
    while 'd1' not in gs.mav:
        time.sleep(0.2)
    configure_oa_params(gs.mav['d1'])
    _keepalive = start_lidar_bridge()   # must stay referenced or the Node gets GC'd
    threading.Event().wait()


if __name__ == '__main__':
    import signal
    import sys
    signal.signal(signal.SIGINT, lambda s, f: sys.exit(0))

    threading.Thread(target=wait_for_drone_then_bridge, daemon=True).start()
    gs.app.run(port=5000, debug=False, use_reloader=False, threaded=True)
