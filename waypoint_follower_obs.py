"""Fly a QGC WPL waypoint file while reactively avoiding lidar-detected
obstacles -- entirely on the companion-computer side, not via ArduPilot's
own OA/BendyRuler.

Why not just use ArduCopter's OA (like grid_server_obs.py tried)? Checked
ArduCopter/mode_guided.cpp directly: ModeGuided::set_destination() only
routes through wp_nav (and therefore AP_OAPathPlanner/BendyRuler) when
GUID_OPTIONS enables "use wpnav for position control"; otherwise a plain
SET_POSITION_TARGET_GLOBAL_INT (position bits only, which is what this
kind of companion-computer control loop sends) drives pos_control
directly, bypassing OA entirely. Rather than depend on that GUID_OPTIONS
path, this script picks each intermediate target itself.

Local planner: "steer to nearest clear sector". Each cycle it computes the
body-relative bearing toward the current waypoint, checks a window of
lidar sectors around that bearing for anything closer than
SAFETY_DISTANCE_M, and if blocked, searches outward (both directions) for
the nearest sector-window that IS clear, then sends a GUIDED position
target a short STEP_DISTANCE_M along that heading. Repeating this every
cycle makes the vehicle curve around obstacles and re-converge on the
waypoint once past them.

Run with the venv that can see gz.transport13 / gz.msgs10 (system
dist-packages), e.g.:
    python waypoint_follower_obs.py mission.waypoints
Waypoint file: same QGC WPL 110 format as ArduPilot/MAVProxy's `wp save`
or `fence save` (index, current, frame, command, p1-4, lat, lon, alt, autocontinue).
"""

import os
os.environ.setdefault('MAVLINK20', '1')   # needed for obstacle_distance_send (PRX1 keepalive)

import argparse
import math
import random
import subprocess
import tempfile
import threading
import time

import numpy as np
from pymavlink import mavutil

import gz.transport13 as transport
from gz.msgs10.pointcloud_packed_pb2 import PointCloudPacked

MAVLINK_CONNECTION = 'udp:127.0.0.1:14550'
LIDAR_TOPIC = '/drone_lidar/scan/points'

N_SECTORS = 72
SECTOR_DEG = 360.0 / N_SECTORS
LIDAR_MAX_RANGE_M = 25.0
NO_RETURN_M = 9999.0

ARRIVAL_RADIUS_M = 1.5
STEP_DISTANCE_M = 4.0          # how far ahead each control update aims
SAFETY_DISTANCE_M = 4.0        # obstacle inside this range in the chosen heading triggers a detour
CLEARANCE_HALFWIDTH_DEG = 15.0 # heading must also be clear this many degrees either side

EARTH_RADIUS_M = 6371000.0

# ── test-obstacle spawning ──────────────────────────────────────────────
WORLD_NAME = 'iris_runway'
ORIGIN_LAT = -35.363262
ORIGIN_LON = 149.165237
OBSTACLE_RADIUS_MIN_M = 0.3
OBSTACLE_RADIUS_MAX_M = 0.8
OBSTACLE_HEIGHT_MARGIN_M = (2.0, 4.0)   # added on top of cruise alt so it's guaranteed to span it
OBSTACLE_ZIGZAG_OFFSET_M = 0.25   # perpendicular offset, alternating side, so obstacles force a zigzag


# ── waypoint file (QGC WPL 110, same format as ArduPilot `wp save`) ────────
def load_waypoints(path):
    waypoints = []
    with open(path) as f:
        for line in f:
            if line.startswith('QGC') or not line.strip():
                continue
            p = line.split()
            if int(p[0]) == 0:
                continue   # item 0 is always the home position, not a nav waypoint
            waypoints.append((float(p[8]), float(p[9]), float(p[10])))
    return waypoints


# ── geometry ────────────────────────────────────────────────────────────
def haversine_m(lat1, lon1, lat2, lon2):
    dlat = math.radians(lat2 - lat1)
    dlon = math.radians(lon2 - lon1)
    a = (math.sin(dlat / 2) ** 2 +
         math.cos(math.radians(lat1)) * math.cos(math.radians(lat2)) * math.sin(dlon / 2) ** 2)
    return EARTH_RADIUS_M * 2 * math.atan2(math.sqrt(a), math.sqrt(1 - a))


def bearing_deg(lat1, lon1, lat2, lon2):
    dlon = math.radians(lon2 - lon1)
    la1, la2 = math.radians(lat1), math.radians(lat2)
    y = math.sin(dlon) * math.cos(la2)
    x = math.cos(la1) * math.sin(la2) - math.sin(la1) * math.cos(la2) * math.cos(dlon)
    return math.degrees(math.atan2(y, x)) % 360.0


def project(lat, lon, bearing, dist_m):
    br = math.radians(bearing)
    la1 = math.radians(lat)
    ad = dist_m / EARTH_RADIUS_M
    la2 = math.asin(math.sin(la1) * math.cos(ad) + math.cos(la1) * math.sin(ad) * math.cos(br))
    lo2 = math.radians(lon) + math.atan2(math.sin(br) * math.sin(ad) * math.cos(la1),
                                          math.cos(ad) - math.sin(la1) * math.sin(la2))
    return math.degrees(la2), math.degrees(lo2)


def gps_to_gz(lat, lon):
    return ((lon - ORIGIN_LON) * 111320 * math.cos(math.radians(ORIGIN_LAT)),
            (lat - ORIGIN_LAT) * 111320)


def spawn_sdf(sdf_str):
    with tempfile.NamedTemporaryFile(mode='w', suffix='.sdf', delete=False) as f:
        f.write(sdf_str)
        fname = f.name
    subprocess.run(['gz', 'service', '-s', f'/world/{WORLD_NAME}/create',
        '--reqtype', 'gz.msgs.EntityFactory', '--reptype', 'gz.msgs.Boolean',
        '--timeout', '5000', '--req', f'sdf_filename: "{fname}"'], capture_output=True)
    time.sleep(0.5)
    os.unlink(fname)


def spawn_obstacles_between(wp_a, wp_b, n, cruise_alt_m):
    """Spawn n static cylinders in a zigzag pattern along the straight-line
    path from wp_a to wp_b (alternating sides of the leg), tall enough to
    guarantee they span cruise_alt_m."""
    lat_a, lon_a = wp_a[0], wp_a[1]
    lat_b, lon_b = wp_b[0], wp_b[1]
    leg_bearing = bearing_deg(lat_a, lon_a, lat_b, lon_b)
    for i in range(n):
        t = (i + 1) / (n + 1)   # evenly spaced along the segment, e.g. 1/4, 2/4, 3/4 for n=3
        lat = lat_a + t * (lat_b - lat_a)
        lon = lon_a + t * (lon_b - lon_a)
        side = 1 if i % 2 == 0 else -1   # alternate left/right of the direct line
        lat, lon = project(lat, lon, (leg_bearing + 90 * side) % 360.0, OBSTACLE_ZIGZAG_OFFSET_M)
        x, y = gps_to_gz(lat, lon)
        radius = random.uniform(OBSTACLE_RADIUS_MIN_M, OBSTACLE_RADIUS_MAX_M)
        height = cruise_alt_m + random.uniform(*OBSTACLE_HEIGHT_MARGIN_M)
        cr, cg, cb = random.uniform(0.1, 1.0), random.uniform(0.1, 1.0), random.uniform(0.1, 1.0)
        spawn_sdf(f"""<?xml version='1.0'?><sdf version='1.9'>
  <model name='flightpath_obstacle_{i}_{int(time.time() * 1000)}'><static>1</static>
    <pose>{x:.4f} {y:.4f} {height / 2:.4f} 0 0 0</pose>
    <link name='link'><visual name='v'>
      <geometry><cylinder><radius>{radius:.3f}</radius><length>{height:.3f}</length></cylinder></geometry>
      <material><ambient>{cr:.3f} {cg:.3f} {cb:.3f} 1</ambient>
        <diffuse>{cr:.3f} {cg:.3f} {cb:.3f} 1</diffuse></material>
    </visual></link>
  </model></sdf>""")
    print(f"Spawned {n} obstacles between {wp_a[:2]} and {wp_b[:2]}")


# ── lidar -> per-sector minimum range (meters), body-frame ─────────────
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
    """Latest per-sector minimum range (m), indexed by body-frame compass
    bearing (0 = straight ahead, clockwise-positive, matching vehicle yaw)."""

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


def choose_heading(sectors_m: np.ndarray, desired_bearing_deg: float):
    """Return the body-relative bearing (deg) to actually fly this cycle,
    or None if boxed in on every side."""
    half_w = max(1, round(CLEARANCE_HALFWIDTH_DEG / SECTOR_DEG))

    def clear(center_idx):
        for k in range(-half_w, half_w + 1):
            if sectors_m[(center_idx + k) % N_SECTORS] < SAFETY_DISTANCE_M:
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


# ── vehicle state (kept fresh by a background thread) ──────────────────
class VehicleState:
    def __init__(self, conn):
        self.conn = conn
        self.lat = self.lon = self.heading = None
        self.alt_rel_m = None
        self._lock = threading.Lock()
        threading.Thread(target=self._loop, daemon=True).start()

    def _loop(self):
        while True:
            msg = self.conn.recv_match(type='GLOBAL_POSITION_INT', blocking=True, timeout=2)
            if msg:
                with self._lock:
                    self.lat = msg.lat / 1e7
                    self.lon = msg.lon / 1e7
                    self.alt_rel_m = msg.relative_alt / 1000.0
                    if msg.hdg != 65535:
                        self.heading = msg.hdg / 100.0

    def get(self):
        with self._lock:
            return self.lat, self.lon, self.heading

    def get_alt(self):
        with self._lock:
            return self.alt_rel_m


# ── mavlink helpers ─────────────────────────────────────────────────────
def arm_and_takeoff(conn, alt_m):
    conn.set_mode('GUIDED')
    time.sleep(0.5)
    conn.mav.command_long_send(conn.target_system, conn.target_component,
        mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, 1, 0, 0, 0, 0, 0, 0)
    time.sleep(1)
    conn.mav.command_long_send(conn.target_system, conn.target_component,
        mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, 0, alt_m)


def send_pos(conn, lat, lon, alt_m):
    conn.mav.set_position_target_global_int_send(
        0, conn.target_system, conn.target_component,
        mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
        0b0000111111111000, int(lat * 1e7), int(lon * 1e7), alt_m, 0, 0, 0, 0, 0, 0, 0, 0)


PRX_KEEPALIVE_CONNECTION = 'tcp:127.0.0.1:5762'


def start_prx_keepalive():
    """Avoidance here is done entirely by this script's own local planner
    (see choose_heading), not ArduPilot's OA -- but PRX1_TYPE is likely
    still set to MAVLink from an earlier session (it persists across
    reboots), so the autopilot will block arming on 'PRX1: No Data'
    forever unless *something* feeds it. Keep it satisfied with a
    permanent 'no obstacles anywhere' reading; the real obstacle reactions
    only ever come from this script's own MAVLink position targets.

    Uses its own dedicated connection (not the main `conn`) -- sharing one
    connection between concurrent reader/writer threads bit us before in
    grid_server_obs.py, so this avoids that whole class of bug."""
    link = mavutil.mavlink_connection(PRX_KEEPALIVE_CONNECTION, source_system=244)
    link.wait_heartbeat(timeout=10)
    link.param_set_send('PRX1_TYPE', 2.0)
    no_obstacles = [65535] * N_SECTORS

    def loop():
        while True:
            try:
                link.mav.obstacle_distance_send(
                    int(time.time() * 1e6), mavutil.mavlink.MAV_DISTANCE_SENSOR_LASER,
                    no_obstacles, 0, 10, 2500,
                    increment_f=SECTOR_DEG, frame=mavutil.mavlink.MAV_FRAME_BODY_FRD)
            except Exception:
                import traceback
                traceback.print_exc()
            time.sleep(0.2)

    threading.Thread(target=loop, daemon=True).start()
    print(f"PRX1 keepalive running on {PRX_KEEPALIVE_CONNECTION}")


def rtl(conn):
    conn.mav.command_long_send(conn.target_system, conn.target_component,
        mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH, 0, 0, 0, 0, 0, 0, 0, 0)


def run_lidar_top_view(sectors: LidarSectors):
    """Live top-down (body-frame) scatter of the raw lidar point cloud:
    nose points up, right is right. Runs on the main thread (required by
    matplotlib's GUI backends) while flight logic runs in a background thread."""
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation

    fig, ax = plt.subplots(figsize=(6, 6))
    ax.set_xlim(-LIDAR_MAX_RANGE_M, LIDAR_MAX_RANGE_M)
    ax.set_ylim(-LIDAR_MAX_RANGE_M, LIDAR_MAX_RANGE_M)
    ax.set_aspect('equal')
    ax.set_title('Lidar point cloud (top view, nose = up)')
    scatter = ax.scatter([], [], s=2, color='tab:blue')

    def update(_frame):
        points = sectors.get_points()
        # Gazebo's link frame is FLU (x = forward, y = left); plot forward as
        # up and right as +x, so flip y's sign.
        scatter.set_offsets(np.column_stack((-points[:, 1], points[:, 0])) if points.shape[0] else np.empty((0, 2)))
        return (scatter,)

    ani = FuncAnimation(fig, update, interval=200, cache_frame_data=False)
    plt.tight_layout()
    plt.show()


def fly_mission(waypoints, args, sectors):
    conn = mavutil.mavlink_connection(MAVLINK_CONNECTION)
    conn.wait_heartbeat()
    start_prx_keepalive()
    print("Connected to vehicle")

    node = transport.Node()
    if not node.subscribe(PointCloudPacked, LIDAR_TOPIC, sectors.on_cloud):
        raise RuntimeError(f"Failed to subscribe to {LIDAR_TOPIC}")
    print(f"Subscribed to {LIDAR_TOPIC}")

    state = VehicleState(conn)
    while state.get()[0] is None:
        time.sleep(0.2)

    arm_and_takeoff(conn, args.alt)
    print(f"Climbing to {args.alt}m before trusting the lidar "
          f"(close to the ground it can see the fence/podiums/terrain in every direction)")
    while True:
        alt = state.get_alt()
        if alt is not None and alt >= 0.9 * args.alt:
            break
        time.sleep(0.3)
    print(f"Reached cruise altitude ({alt:.1f}m) -- starting obstacle-avoidance navigation")

    for i, (wp_lat, wp_lon, wp_alt) in enumerate(waypoints):
        print(f"-> waypoint {i + 1}/{len(waypoints)}: {wp_lat:.7f}, {wp_lon:.7f}")
        while True:
            lat, lon, heading = state.get()
            if heading is None:
                time.sleep(0.2)
                continue

            dist = haversine_m(lat, lon, wp_lat, wp_lon)
            if dist < ARRIVAL_RADIUS_M:
                break

            desired_world_bearing = bearing_deg(lat, lon, wp_lat, wp_lon)
            desired_body_bearing = (desired_world_bearing - heading) % 360.0

            safe_body_bearing = choose_heading(sectors.get(), desired_body_bearing)
            if safe_body_bearing is None:
                print("  boxed in on all sides -- holding position")
                time.sleep(0.3)
                continue

            safe_world_bearing = (safe_body_bearing + heading) % 360.0
            step = min(STEP_DISTANCE_M, dist)
            target_lat, target_lon = project(lat, lon, safe_world_bearing, step)
            send_pos(conn, target_lat, target_lon, args.alt)
            time.sleep(0.3)

    print("All waypoints reached -- returning to launch")
    rtl(conn)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('waypoints_file', help='QGC WPL 110 waypoint file (lat/lon/alt per line)')
    ap.add_argument('--alt', type=float, default=5.0, help='cruise altitude, meters (default: 5)')
    ap.add_argument('--no-obstacles', action='store_true',
                     help='skip spawning the 2 test obstacles on every leg between consecutive waypoints')
    ap.add_argument('--no-viz', action='store_true',
                     help='disable the live lidar top-view plot (run headless)')
    args = ap.parse_args()

    waypoints = load_waypoints(args.waypoints_file)
    print(f"Loaded {len(waypoints)} waypoints from {args.waypoints_file}")

    if not args.no_obstacles:
        for i in range(len(waypoints) - 1):
            spawn_obstacles_between(waypoints[i], waypoints[i + 1], 3, args.alt)

    sectors = LidarSectors()
    mission_thread = threading.Thread(target=fly_mission, args=(waypoints, args, sectors), daemon=True)
    mission_thread.start()

    if args.no_viz:
        mission_thread.join()
    else:
        run_lidar_top_view(sectors)


if __name__ == '__main__':
    main()
