"""Forest obstacle course for the setup_sim.sh fleet.

Spawns a staggered "forest" of cylinders between 2 marked corners, then
flies the N drones setup_sim.sh already created (iris1..irisN) each
through its own parallel lane, reactively dodging trees with lidar.
Shows a live top-down lidar point cloud for one drone (--viz-drone,
default 2 = iris2).

Usage:
  1. Mark the rectangle's 2 corners (MAVProxy: `wp draw inc`, click 2
     points, `wp save corners.waypoints`).
  2. `./setup_sim.sh N`, `gz sim -v4 -r iris_runway_temp.sdf`, and have N
     SITL instances running (instance i-1 on MAVLink port 14550+(i-1)*10).
  3. python forest_mission.py corners.waypoints 4 --alt 5

Same local planner and PRX1 keepalive as waypoint_follower_obs.py -- see
that file for why this bypasses ArduCopter's own OA/BendyRuler.

Run with the venv that can see gz.transport13 / gz.msgs10.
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

# drone i (1-indexed) is SITL instance i-1: MAVLink on 14550+(i-1)*10,
# same step grid_server.py/setup_sim.sh use for their own ports.
BASE_MAVLINK_PORT = 14550
BASE_PRX_TCP_PORT = 5762
PORT_STEP = 10

N_SECTORS = 72
SECTOR_DEG = 360.0 / N_SECTORS
LIDAR_MAX_RANGE_M = 25.0
NO_RETURN_M = 9999.0

ARRIVAL_RADIUS_M = 1.5
STEP_DISTANCE_M = 4.0          # how far ahead each control update aims
SAFETY_DISTANCE_M = 4.0        # obstacle inside this range in the chosen heading triggers a detour
CLEARANCE_HALFWIDTH_DEG = 15.0 # heading must also be clear this many degrees either side

EARTH_RADIUS_M = 6371000.0

# must match the running world's <spherical_coordinates>
WORLD_NAME = 'iris_runway'
ORIGIN_LAT = -35.363262
ORIGIN_LON = 149.165237

TREE_RADIUS_MIN_M = 0.2
TREE_RADIUS_MAX_M = 0.5
TREE_HEIGHT_MARGIN_M = (2.0, 4.0)   # added on top of cruise alt so it's guaranteed to span it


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


def latlon_to_local(lat, lon, ref_lat, ref_lon):
    """Flat-earth approx: +x = east, +y = north, meters."""
    x = (lon - ref_lon) * 111320 * math.cos(math.radians(ref_lat))
    y = (lat - ref_lat) * 111320
    return x, y


def local_to_latlon(x, y, ref_lat, ref_lon):
    lat = ref_lat + y / 111320
    lon = ref_lon + x / (111320 * math.cos(math.radians(ref_lat)))
    return lat, lon


def gps_to_gz(lat, lon):
    """Local coords relative to the gz world's own origin, for spawning."""
    return ((lon - ORIGIN_LON) * 111320 * math.cos(math.radians(ORIGIN_LAT)),
            (lat - ORIGIN_LAT) * 111320)


# ── corners file (QGC WPL 110, same format as ArduPilot `wp save`) ────────
def load_corners(path):
    corners = []
    with open(path) as f:
        for line in f:
            if line.startswith('QGC') or not line.strip():
                continue
            p = line.split()
            if int(p[0]) == 0:
                continue   # item 0 is home, not a corner
            corners.append((float(p[8]), float(p[9])))
    return corners


# ── forest generation + spawning ───────────────────────────────────────
def spawn_sdf(sdf_str):
    with tempfile.NamedTemporaryFile(mode='w', suffix='.sdf', delete=False) as f:
        f.write(sdf_str)
        fname = f.name
    subprocess.run(['gz', 'service', '-s', f'/world/{WORLD_NAME}/create',
        '--reqtype', 'gz.msgs.EntityFactory', '--reptype', 'gz.msgs.Boolean',
        '--timeout', '5000', '--req', f'sdf_filename: "{fname}"'], capture_output=True)
    time.sleep(0.5)
    os.unlink(fname)


def spawn_tree(lat, lon, cruise_alt_m, rng, index):
    x, y = gps_to_gz(lat, lon)
    radius = rng.uniform(TREE_RADIUS_MIN_M, TREE_RADIUS_MAX_M)
    height = cruise_alt_m + rng.uniform(*TREE_HEIGHT_MARGIN_M)
    cr = rng.uniform(0.25, 0.45)   # earthy brown/green tones, not rainbow --
    cg = rng.uniform(0.15, 0.35)   # meant to read as a forest, not a test rig
    cb = rng.uniform(0.05, 0.15)
    spawn_sdf(f"""<?xml version='1.0'?><sdf version='1.9'>
  <model name='forest_tree_{index}_{int(time.time() * 1000)}'><static>1</static>
    <pose>{x:.4f} {y:.4f} {height / 2:.4f} 0 0 0</pose>
    <link name='link'><visual name='v'>
      <geometry><cylinder><radius>{radius:.3f}</radius><length>{height:.3f}</length></cylinder></geometry>
      <material><ambient>{cr:.3f} {cg:.3f} {cb:.3f} 1</ambient>
        <diffuse>{cr:.3f} {cg:.3f} {cb:.3f} 1</diffuse></material>
    </visual></link>
  </model></sdf>""")


def lidar_topic_for_drone(n):
    """Matches setup_sim.sh's patch: drone 1 keeps the bare topic name,
    drone n>=2 gets it prefixed with its own number."""
    return 'drone_lidar/scan' if n == 1 else f'drone{n}_lidar/scan'


def build_forest(corners, args):
    """Returns (tree_latlon, lanes); lanes is one (start, end) per drone,
    evenly dividing the rectangle's near/far edge into args.num_drones
    equal-width lanes."""
    (lat1, lon1), (lat2, lon2) = corners
    ref_lat = (lat1 + lat2) / 2.0
    ref_lon = (lon1 + lon2) / 2.0
    x1, y1 = latlon_to_local(lat1, lon1, ref_lat, ref_lon)
    x2, y2 = latlon_to_local(lat2, lon2, ref_lat, ref_lon)
    x_min, x_max = sorted((x1, x2))
    y_min, y_max = sorted((y1, y2))
    width_x = x_max - x_min    # east-west extent, meters
    height_y = y_max - y_min   # north-south extent, meters

    travel_along_y = height_y >= width_x if args.axis == 'long' else height_y < width_x
    if travel_along_y:
        travel_min, travel_max, perp_min, perp_max = y_min, y_max, x_min, x_max
    else:
        travel_min, travel_max, perp_min, perp_max = x_min, x_max, y_min, y_max

    rng = random.Random(args.seed)
    n_rows = max(1, int((travel_max - travel_min) / args.row_spacing) + 1)
    n_cols = max(1, int((perp_max - perp_min) / args.col_spacing) + 1)

    tree_latlon = []
    for r in range(n_rows):
        stagger = (args.col_spacing / 2.0) if r % 2 else 0.0
        travel = travel_min + r * args.row_spacing
        for c in range(n_cols):
            perp = perp_min + c * args.col_spacing + stagger
            if perp > perp_max + 1e-6:
                continue   # staggered row's last column can fall outside the rectangle
            perp += rng.uniform(-args.jitter, args.jitter)
            travel_j = travel + rng.uniform(-args.jitter, args.jitter)
            x, y = (perp, travel_j) if travel_along_y else (travel_j, perp)
            tree_latlon.append(local_to_latlon(x, y, ref_lat, ref_lon))

    lane_width = (perp_max - perp_min) / args.num_drones
    lanes = []
    for i in range(args.num_drones):
        perp_mid = perp_min + (i + 0.5) * lane_width
        start_xy = (perp_mid, travel_min - args.edge_offset) if travel_along_y else (travel_min - args.edge_offset, perp_mid)
        end_xy = (perp_mid, travel_max + args.edge_offset) if travel_along_y else (travel_max + args.edge_offset, perp_mid)
        lanes.append((local_to_latlon(*start_xy, ref_lat, ref_lon),
                      local_to_latlon(*end_xy, ref_lat, ref_lon)))

    print(f"Rectangle: {width_x:.1f}m (E-W) x {height_y:.1f}m (N-S), "
          f"traveling {'N-S' if travel_along_y else 'E-W'}")
    print(f"Placing {len(tree_latlon)} trees ({n_rows} rows x up to {n_cols} cols, staggered)")
    print(f"{args.num_drones} lane(s), {lane_width:.1f}m wide each")

    return tree_latlon, lanes


# ── lidar -> per-sector minimum range (meters) + raw points, body-frame ─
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


def set_speed(conn, spd):
    conn.mav.command_long_send(conn.target_system, conn.target_component,
        mavutil.mavlink.MAV_CMD_DO_CHANGE_SPEED, 0, 1, spd, -1, 0, 0, 0, 0)


def start_prx_keepalive(port, source_system):
    """PRX1_TYPE may still be set to MAVLink from an earlier session, which
    blocks arming on 'PRX1: No Data' unless something feeds it -- send a
    permanent 'no obstacles' reading (real avoidance is our own local
    planner, see choose_heading). Own connection per drone, since sharing
    one across threads broke silently in grid_server_obs.py."""
    connection_str = f'tcp:127.0.0.1:{port}'
    link = mavutil.mavlink_connection(connection_str, source_system=source_system)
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
    print(f"PRX1 keepalive running on {connection_str}")


def rtl(conn):
    conn.mav.command_long_send(conn.target_system, conn.target_component,
        mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH, 0, 0, 0, 0, 0, 0, 0, 0)


# ── live top-down lidar point cloud view ────────────────────────────────
def run_lidar_top_view(sectors: LidarSectors, drone_n: int):
    """Top-down scatter of one drone's raw lidar point cloud, nose up.
    Runs on the main thread (required by matplotlib); flight runs in
    background threads for every drone."""
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation

    fig, ax = plt.subplots(figsize=(6, 6))
    ax.set_xlim(-LIDAR_MAX_RANGE_M, LIDAR_MAX_RANGE_M)
    ax.set_ylim(-LIDAR_MAX_RANGE_M, LIDAR_MAX_RANGE_M)
    ax.set_aspect('equal')
    ax.set_title(f'iris{drone_n} lidar point cloud (top view, nose = up)')
    scatter = ax.scatter([], [], s=2, color='tab:blue')
    ax.scatter([0], [0], s=60, color='red', zorder=5)   # the drone itself

    def update(_frame):
        points = sectors.get_points()
        # Gazebo's link frame is FLU (x = forward, y = left); plot forward
        # as up and right as +x, so flip y's sign.
        scatter.set_offsets(np.column_stack((-points[:, 1], points[:, 0])) if points.shape[0] else np.empty((0, 2)))
        return (scatter,)

    ani = FuncAnimation(fig, update, interval=200, cache_frame_data=False)
    plt.tight_layout()
    plt.show()


# ── flight ──────────────────────────────────────────────────────────────
def fly_mission(index, waypoints, args, sectors):
    n = index + 1
    mav_port = BASE_MAVLINK_PORT + index * PORT_STEP
    prx_port = BASE_PRX_TCP_PORT + index * PORT_STEP
    lidar_topic = f'/{lidar_topic_for_drone(n)}/points'

    conn = mavutil.mavlink_connection(f'udp:127.0.0.1:{mav_port}')
    conn.wait_heartbeat()
    start_prx_keepalive(prx_port, source_system=244 + index)
    print(f"[drone{n}] Connected to vehicle on port {mav_port}")

    node = transport.Node()
    if not node.subscribe(PointCloudPacked, lidar_topic, sectors.on_cloud):
        raise RuntimeError(f"[drone{n}] Failed to subscribe to {lidar_topic}")
    print(f"[drone{n}] Subscribed to {lidar_topic}")

    state = VehicleState(conn)
    while state.get()[0] is None:
        time.sleep(0.2)

    arm_and_takeoff(conn, args.alt)
    set_speed(conn, args.speed)
    print(f"[drone{n}] Climbing to {args.alt}m before trusting the lidar "
          f"(close to the ground it can see the fence/podiums/terrain in every direction)")
    while True:
        alt = state.get_alt()
        if alt is not None and alt >= 0.9 * args.alt:
            break
        time.sleep(0.3)
    print(f"[drone{n}] Reached cruise altitude ({alt:.1f}m) -- starting obstacle-avoidance navigation")

    for i, (wp_lat, wp_lon) in enumerate(waypoints):
        print(f"[drone{n}] -> waypoint {i + 1}/{len(waypoints)}: {wp_lat:.7f}, {wp_lon:.7f}")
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
                print(f"[drone{n}]   boxed in on all sides -- holding position")
                time.sleep(0.3)
                continue

            safe_world_bearing = (safe_body_bearing + heading) % 360.0
            step = min(STEP_DISTANCE_M, dist)
            target_lat, target_lon = project(lat, lon, safe_world_bearing, step)
            send_pos(conn, target_lat, target_lon, args.alt)
            time.sleep(0.3)

    print(f"[drone{n}] End point reached -- returning to launch")
    rtl(conn)


def main():
    ap = argparse.ArgumentParser(description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('corners_file', help='QGC WPL file with exactly 2 waypoints -- the rectangle corners')
    ap.add_argument('num_drones', nargs='?', type=int, default=1,
                     help='fleet size -- lanes divide the rectangle\'s near/far edge evenly (default: 1)')
    ap.add_argument('--alt', type=float, default=5.0,
                     help='cruise altitude, meters (default: 5) -- sets tree height and flight altitude')
    ap.add_argument('--speed', type=float, default=8.0,
                     help='cruise speed, m/s (default: 8, faster than ArduCopter\'s stock ~5 m/s WPNAV_SPEED)')
    ap.add_argument('--row-spacing', type=float, default=6.0,
                     help='spacing between tree rows along the flight direction, meters (default: 6)')
    ap.add_argument('--col-spacing', type=float, default=6.0,
                     help='spacing between trees across a row, meters (default: 6)')
    ap.add_argument('--jitter', type=float, default=1.0,
                     help='max random position jitter per tree, meters (default: 1)')
    ap.add_argument('--edge-offset', type=float, default=15.0,
                     help='distance of the start/end points outside the rectangle, meters (default: 15)')
    ap.add_argument('--axis', choices=['long', 'short'], default='long',
                     help='fly along the rectangle\'s longer or shorter axis (default: long)')
    ap.add_argument('--seed', type=int, default=None, help='random seed for reproducible tree placement')
    ap.add_argument('--no-spawn', action='store_true',
                     help='skip spawning trees in the running gz sim (e.g. a second run reusing the same forest)')
    ap.add_argument('--no-viz', action='store_true',
                     help='disable the live lidar point-cloud plot (run headless)')
    ap.add_argument('--viz-drone', type=int, default=2,
                     help='1-indexed drone whose lidar point cloud the plot shows (default: 2, i.e. iris2)')
    args = ap.parse_args()

    corners = load_corners(args.corners_file)
    if len(corners) != 2:
        raise SystemExit(f"Expected exactly 2 waypoints (the rectangle corners) in "
                          f"{args.corners_file}, found {len(corners)}")
    if args.num_drones < 1:
        raise SystemExit("num_drones must be at least 1")
    if not (1 <= args.viz_drone <= args.num_drones):
        raise SystemExit(f"--viz-drone must be between 1 and num_drones ({args.num_drones})")

    tree_latlon, lanes = build_forest(corners, args)

    if args.no_spawn:
        print("--no-spawn: skipped spawning trees in gz")
    else:
        rng = random.Random(args.seed)
        for i, (lat, lon) in enumerate(tree_latlon):
            spawn_tree(lat, lon, args.alt, rng, i)
        print(f"Spawned {len(tree_latlon)} trees")

    print(f"Flying {args.num_drones} drone(s) already spawned by setup_sim.sh (iris1..iris{args.num_drones}) -- "
          f"have that many ArduPilot SITL instances running on ports "
          f"{BASE_MAVLINK_PORT}..{BASE_MAVLINK_PORT + (args.num_drones - 1) * PORT_STEP} first.")

    mission_threads = []
    viz_sectors = None
    for i, (start_latlon, end_latlon) in enumerate(lanes):
        n = i + 1
        print(f"[drone{n}] start: {start_latlon[0]:.7f}, {start_latlon[1]:.7f}  "
              f"end: {end_latlon[0]:.7f}, {end_latlon[1]:.7f}")

        sectors = LidarSectors()
        if n == args.viz_drone:
            viz_sectors = sectors
        t = threading.Thread(target=fly_mission, args=(i, [start_latlon, end_latlon], args, sectors), daemon=True)
        mission_threads.append(t)
        t.start()

    if args.no_viz:
        for t in mission_threads:
            t.join()
    else:
        run_lidar_top_view(viz_sectors, args.viz_drone)


if __name__ == '__main__':
    main()
