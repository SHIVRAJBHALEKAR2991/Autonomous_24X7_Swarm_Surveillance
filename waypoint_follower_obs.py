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
--safety-distance, and if blocked, searches outward (both directions) for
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
import random
import threading
import time

from pymavlink import mavutil

import gz.transport13 as transport
from gz.msgs10.pointcloud_packed_pb2 import PointCloudPacked

from swarm_common.geo import haversine_m, bearing_deg, project, gps_to_gz
from swarm_common.gazebo import spawn_cylinder
from swarm_common.lidar import LidarSectors, choose_heading, LIDAR_MAX_RANGE_M
from swarm_common.mavlink import (VehicleState, arm_and_takeoff, send_pos,
                                   rtl, start_prx_keepalive)

MAVLINK_CONNECTION = 'udp:127.0.0.1:14550'
LIDAR_TOPIC = '/drone_lidar/scan/points'
PRX_KEEPALIVE_CONNECTION = 'tcp:127.0.0.1:5762'

ARRIVAL_RADIUS_M = 1.5
STEP_DISTANCE_M = 4.0   # how far ahead each control update aims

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
        x, y = gps_to_gz(lat, lon, ORIGIN_LAT, ORIGIN_LON)
        radius = random.uniform(OBSTACLE_RADIUS_MIN_M, OBSTACLE_RADIUS_MAX_M)
        height = cruise_alt_m + random.uniform(*OBSTACLE_HEIGHT_MARGIN_M)
        rgb = (random.uniform(0.1, 1.0), random.uniform(0.1, 1.0), random.uniform(0.1, 1.0))
        spawn_cylinder(WORLD_NAME, f'flightpath_obstacle_{i}_{int(time.time() * 1000)}',
                       x, y, height, radius, rgb)
    print(f"Spawned {n} obstacles between {wp_a[:2]} and {wp_b[:2]}")


def run_lidar_top_view(sectors: LidarSectors):
    """Live top-down (body-frame) scatter of the raw lidar point cloud:
    nose points up, right is right. Runs on the main thread (required by
    matplotlib's GUI backends) while flight logic runs in a background thread."""
    import numpy as np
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
    start_prx_keepalive(PRX_KEEPALIVE_CONNECTION, source_system=244)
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

            safe_body_bearing = choose_heading(sectors.get(), desired_body_bearing,
                                                args.safety_distance, args.clearance_halfwidth)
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
    ap.add_argument('--safety-distance', type=float, default=4.0,
                     help='obstacle inside this range (m) along the chosen heading triggers a detour (default: 4)')
    ap.add_argument('--clearance-halfwidth', type=float, default=15.0,
                     help='heading must also be clear this many degrees either side, deg (default: 15)')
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
