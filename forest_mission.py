"""Forest obstacle course for the setup_sim.sh fleet.

Spawns a staggered "forest" of cylinders between 2 marked corners, then
flies the N drones setup_sim.sh already created (iris1..irisN) each
through its own parallel lane, reactively dodging trees with lidar. Each
drone then turns around and flies back through the forest to its start
point before landing. Shows a live top-down lidar point cloud for one
drone (iris2).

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
import random
import threading
import time

from pymavlink import mavutil

import gz.transport13 as transport
from gz.msgs10.pointcloud_packed_pb2 import PointCloudPacked

from swarm_common.geo import haversine_m, bearing_deg, project, latlon_to_local, local_to_latlon, gps_to_gz
from swarm_common.gazebo import spawn_cylinder
from swarm_common.lidar import LidarSectors, choose_heading, LIDAR_MAX_RANGE_M
from swarm_common.mavlink import (VehicleState, arm_and_takeoff, send_pos, set_speed,
                                   rtl, yaw_relative, start_prx_keepalive)

# drone i (1-indexed) is SITL instance i-1: MAVLink on 14550+(i-1)*10,
# same step grid_server.py/setup_sim.sh use for their own ports.
BASE_MAVLINK_PORT = 14550
BASE_PRX_TCP_PORT = 5762
PORT_STEP = 10

ARRIVAL_RADIUS_M = 1.5
STEP_DISTANCE_M = 5.0   # how far ahead each control update aims

# must match the running world's <spherical_coordinates>
WORLD_NAME = 'iris_runway'
ORIGIN_LAT = -35.363262
ORIGIN_LON = 149.165237

TREE_RADIUS_MIN_M = 0.2
TREE_RADIUS_MAX_M = 0.5
TREE_HEIGHT_MARGIN_M = (2.0, 4.0)   # added on top of cruise alt so it's guaranteed to span it

EDGE_OFFSET_M = 15.0   # distance of the start/end points outside the rectangle
JITTER_M = 1.0         # max random position jitter per tree
VIZ_DRONE = 2          # 1-indexed drone whose lidar point cloud the plot shows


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
def spawn_tree(lat, lon, cruise_alt_m, rng, index):
    x, y = gps_to_gz(lat, lon, ORIGIN_LAT, ORIGIN_LON)
    radius = rng.uniform(TREE_RADIUS_MIN_M, TREE_RADIUS_MAX_M)
    height = cruise_alt_m + rng.uniform(*TREE_HEIGHT_MARGIN_M)
    # earthy brown/green tones, not rainbow -- meant to read as a forest, not a test rig
    rgb = (rng.uniform(0.25, 0.45), rng.uniform(0.15, 0.35), rng.uniform(0.05, 0.15))
    spawn_cylinder(WORLD_NAME, f'forest_tree_{index}_{int(time.time() * 1000)}',
                   x, y, height, radius, rgb)


def lidar_topic_for_drone(n):
    """Matches setup_sim.sh's patch: drone 1 keeps the bare topic name,
    drone n>=2 gets it prefixed with its own number."""
    return 'drone_lidar/scan' if n == 1 else f'drone{n}_lidar/scan'


def build_forest(corners, args):
    """Returns (tree_latlon, lanes); lanes is one (start, end) per drone,
    tightly spaced (--lane-spacing) and centered on the rectangle."""
    (lat1, lon1), (lat2, lon2) = corners
    ref_lat = (lat1 + lat2) / 2.0
    ref_lon = (lon1 + lon2) / 2.0
    x1, y1 = latlon_to_local(lat1, lon1, ref_lat, ref_lon)
    x2, y2 = latlon_to_local(lat2, lon2, ref_lat, ref_lon)
    x_min, x_max = sorted((x1, x2))
    y_min, y_max = sorted((y1, y2))
    width_x = x_max - x_min    # east-west extent, meters
    height_y = y_max - y_min   # north-south extent, meters

    travel_along_y = height_y < width_x
    if travel_along_y:
        travel_min, travel_max, perp_min, perp_max = y_min, y_max, x_min, x_max
    else:
        travel_min, travel_max, perp_min, perp_max = x_min, x_max, y_min, y_max

    rng = random.Random()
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
            perp += rng.uniform(-JITTER_M, JITTER_M)
            travel_j = travel + rng.uniform(-JITTER_M, JITTER_M)
            x, y = (perp, travel_j) if travel_along_y else (travel_j, perp)
            tree_latlon.append(local_to_latlon(x, y, ref_lat, ref_lon))

    perp_center = (perp_min + perp_max) / 2.0
    lanes = []
    for i in range(args.num_drones):
        perp_mid = perp_center + (i - (args.num_drones - 1) / 2.0) * args.lane_spacing
        start_xy = (perp_mid, travel_min - EDGE_OFFSET_M) if travel_along_y else (travel_min - EDGE_OFFSET_M, perp_mid)
        end_xy = (perp_mid, travel_max + EDGE_OFFSET_M) if travel_along_y else (travel_max + EDGE_OFFSET_M, perp_mid)
        lanes.append((local_to_latlon(*start_xy, ref_lat, ref_lon),
                      local_to_latlon(*end_xy, ref_lat, ref_lon)))

    print(f"Rectangle: {width_x:.1f}m (E-W) x {height_y:.1f}m (N-S), "
          f"traveling {'N-S' if travel_along_y else 'E-W'}")
    print(f"Placing {len(tree_latlon)} trees ({n_rows} rows x up to {n_cols} cols, staggered)")
    print(f"{args.num_drones} lane(s), {args.lane_spacing:.1f}m apart, centered on the rectangle")

    return tree_latlon, lanes


# ── live top-down lidar point cloud view ────────────────────────────────
def run_lidar_top_view(sectors: LidarSectors, drone_n: int):
    """Top-down scatter of one drone's raw lidar point cloud, nose up.
    Runs on the main thread (required by matplotlib); flight runs in
    background threads for every drone."""
    import numpy as np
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
    start_prx_keepalive(f'tcp:127.0.0.1:{prx_port}', source_system=244 + index)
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

    def goto(wp_lat, wp_lon):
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

            safe_body_bearing = choose_heading(sectors.get(), desired_body_bearing,
                                                args.safety_distance, args.clearance_halfwidth)
            if safe_body_bearing is None:
                print(f"[drone{n}]   boxed in on all sides -- holding position")
                time.sleep(0.3)
                continue

            safe_world_bearing = (safe_body_bearing + heading) % 360.0
            step = min(STEP_DISTANCE_M, dist)
            target_lat, target_lon = project(lat, lon, safe_world_bearing, step)
            send_pos(conn, target_lat, target_lon, args.alt)
            time.sleep(0.3)

    for i, (wp_lat, wp_lon) in enumerate(waypoints):
        print(f"[drone{n}] -> waypoint {i + 1}/{len(waypoints)}: {wp_lat:.7f}, {wp_lon:.7f}")
        goto(wp_lat, wp_lon)

    start_lat, start_lon = waypoints[0]
    print(f"[drone{n}] End point reached -- turning around and flying back through the forest "
          f"to {start_lat:.7f}, {start_lon:.7f}")
    yaw_relative(conn, 180)
    time.sleep(3)   # let the 180 turn finish before the planner starts steering again
    goto(start_lat, start_lon)

    print(f"[drone{n}] Back at start point -- landing")
    rtl(conn)


def main():
    ap = argparse.ArgumentParser(description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('corners_file', help='QGC WPL file with exactly 2 waypoints -- the rectangle corners')
    ap.add_argument('num_drones', nargs='?', type=int, default=1,
                     help='fleet size -- one lane per drone (default: 1)')
    ap.add_argument('--alt', type=float, default=5.0,
                     help='cruise altitude, meters (default: 5) -- sets tree height and flight altitude')
    ap.add_argument('--speed', type=float, default=8.0,
                     help='cruise speed, m/s (default: 8, faster than ArduCopter\'s stock ~5 m/s WPNAV_SPEED)')
    ap.add_argument('--row-spacing', type=float, default=3.0,
                     help='spacing between tree rows along the flight direction, meters (default: 3)')
    ap.add_argument('--col-spacing', type=float, default=3.0,
                     help='spacing between trees across a row, meters (default: 3)')
    ap.add_argument('--lane-spacing', type=float, default=3.0,
                     help='distance between adjacent drones\' lanes, meters (default: 3) -- '
                          'lanes are centered on the rectangle, not spread across its full width')
    ap.add_argument('--safety-distance', type=float, default=2.5,
                     help='obstacle inside this range (m) along the chosen heading triggers a detour '
                          '(default: 2.5) -- raise this if the drone is still clipping trees')
    ap.add_argument('--clearance-halfwidth', type=float, default=15.0,
                     help='heading must also be clear this many degrees either side, deg (default: 15)')
    ap.add_argument('--no-spawn', action='store_true',
                     help='skip spawning trees in the running gz sim (e.g. a second run reusing the same forest)')
    ap.add_argument('--no-viz', action='store_true',
                     help='disable the live lidar point-cloud plot (run headless)')
    args = ap.parse_args()

    corners = load_corners(args.corners_file)
    if len(corners) != 2:
        raise SystemExit(f"Expected exactly 2 waypoints (the rectangle corners) in "
                          f"{args.corners_file}, found {len(corners)}")
    if args.num_drones < 1:
        raise SystemExit("num_drones must be at least 1")

    tree_latlon, lanes = build_forest(corners, args)

    if args.no_spawn:
        print("--no-spawn: skipped spawning trees in gz")
    else:
        rng = random.Random()
        for i, (lat, lon) in enumerate(tree_latlon):
            spawn_tree(lat, lon, args.alt, rng, i)
        print(f"Spawned {len(tree_latlon)} trees")

    print(f"Flying {args.num_drones} drone(s) already spawned by setup_sim.sh (iris1..iris{args.num_drones}) -- "
          f"have that many ArduPilot SITL instances running on ports "
          f"{BASE_MAVLINK_PORT}..{BASE_MAVLINK_PORT + (args.num_drones - 1) * PORT_STEP} first.")

    mission_threads = []
    viz_sectors = None
    viz_drone = min(VIZ_DRONE, args.num_drones)
    for i, (start_latlon, end_latlon) in enumerate(lanes):
        n = i + 1
        print(f"[drone{n}] start: {start_latlon[0]:.7f}, {start_latlon[1]:.7f}  "
              f"end: {end_latlon[0]:.7f}, {end_latlon[1]:.7f}")

        sectors = LidarSectors()
        if n == viz_drone:
            viz_sectors = sectors
        t = threading.Thread(target=fly_mission, args=(i, [start_latlon, end_latlon], args, sectors), daemon=True)
        mission_threads.append(t)
        t.start()

    if args.no_viz:
        for t in mission_threads:
            t.join()
    else:
        run_lidar_top_view(viz_sectors, viz_drone)


if __name__ == '__main__':
    main()
