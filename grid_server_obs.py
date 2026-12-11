"""grid_server.py + lidar-based obstacle avoidance for every drone.

Run exactly like grid_server.py: `python grid_server_obs.py 3 --port 50001`

For each drone n (SITL instance n-1) this adds, on top of grid_server:

  1. A lidar feed into ArduPilot: the drone's gpu_lidar point cloud from
     Gazebo (/drone_lidar/scan/points for drone 1, /droneN_lidar/scan/points
     for N>=2, see setup_sim.sh) is flattened into the 72-sector
     OBSTACLE_DISTANCE message and streamed at 5 Hz over the drone's own
     SERIAL1 TCP port (5762 + (n-1)*10). This keeps PRX1 healthy, so arming
     no longer fails on "PRX1: No Data". Real ranges are only sent while the
     drone is inside the loaded geofence; outside it (or before a fence is
     loaded) it reports "no obstacles", so avoidance is scoped to the
     mission area.

  2. Companion-side steering: GUIDED position targets
     (SET_POSITION_TARGET_GLOBAL_INT, which is all grid_server sends) drive
     ArduCopter's pos_control directly and bypass its own OA/BendyRuler (see
     waypoint_follower_obs.py). So grid_server.send_pos is wrapped: inside
     the geofence and at cruise altitude, if the lidar shows the way to the
     target blocked, the drone is sent a short step toward the nearest clear
     heading instead -- the same planner forest_mission.py uses. With a clear
     path the original target goes out unchanged.

Needs gz.transport13 / gz.msgs10 (system dist-packages, e.g. via a venv
created with --system-site-packages) in addition to grid_server's own
dependencies. Don't run forest_mission.py at the same time: it uses the
same SERIAL1 ports.
"""

import os
os.environ.setdefault('MAVLINK20', '1')   # needed for obstacle_distance_send

import threading
import time
import traceback

import numpy as np
from pymavlink import mavutil

import gz.transport13 as transport
from gz.msgs10.pointcloud_packed_pb2 import PointCloudPacked

import grid_server as gs
import forest_mission as fm   # lidar sectoring + local planner, no side effects on import
from swarm_common.lidar import N_SECTORS, SECTOR_DEG   # moved out of forest_mission in 9c86aa7

BASE_PRX_TCP_PORT = 5762      # SITL SERIAL1 of instance 0; +PORT_STEP per instance
BRIDGE_SOURCE_SYSTEM = 200    # + drone index, so each bridge has its own sysid
FEED_PERIOD_S = 0.2           # PRX1 goes stale after ~500 ms without data
OA_MIN_RANGE_CM = 10          # matches the lidar's <range><min> of 0.1 m
OA_MAX_RANGE_CM = 2500        # matches the lidar's <range><max> of 25 m
MIN_AVOID_ALT_FRACTION = 0.8  # below this share of cruise alt (takeoff/landing) the planner stays out
                              # of the way -- near the ground the lidar sees clutter everywhere

sectors = {name: fm.LidarSectors() for name in gs.DRONE_NAMES}


def drone_in_geofence(name):
    poly = gs.state.get('poly')
    pos = gs.drones.get(name)
    if not poly or not pos:
        return False
    return gs.pip(pos[0], pos[1], poly)


# ── 1. lidar -> ArduPilot proximity feed ─────────────────────────────────
def to_obstacle_distance_cm(sectors_m):
    cm = sectors_m * 100.0
    valid = (cm >= OA_MIN_RANGE_CM) & (cm <= OA_MAX_RANGE_CM)
    return np.where(valid, cm, 65535).astype(np.uint16).tolist()


def configure_oa_params(link):
    for name, value in [
        ('PRX1_TYPE', 2),       # MAVLink proximity backend
        ('OA_TYPE', 1),         # BendyRuler (only acts on wpnav-driven modes)
        ('OA_BR_LOOKAHEAD', 15),
        ('AVOID_ENABLE', 3),    # fence + proximity simple avoidance
    ]:
        link.param_set_send(name, float(value))


def run_lidar_feed(index):
    name = gs.DRONE_NAMES[index]
    n = index + 1
    topic = f'/{fm.lidar_topic_for_drone(n)}/points'
    port = BASE_PRX_TCP_PORT + index * gs.PORT_STEP

    node = transport.Node()   # must stay referenced or the subscription is GC'd
    if not node.subscribe(PointCloudPacked, topic, sectors[name].on_cloud):
        print(f"[{name}] Failed to subscribe to {topic} -- no lidar for this drone")
        return
    print(f"[{name}] Subscribed to {topic}")

    # Own link per drone: sharing gs.mav's connection with mav_thread()
    # made obstacle_distance_send fail silently in an earlier version.
    while True:
        try:
            link = mavutil.mavlink_connection(f'tcp:127.0.0.1:{port}',
                                              source_system=BRIDGE_SOURCE_SYSTEM + index)
            link.wait_heartbeat(timeout=10)
            break
        except Exception as e:
            print(f"[{name}] Waiting for SITL on tcp:{port} ({e})")
            time.sleep(2)
    configure_oa_params(link)
    print(f"[{name}] Lidar feed connected on tcp:{port}")

    no_obstacles = [65535] * N_SECTORS
    was_inside = False
    while True:
        try:
            inside = drone_in_geofence(name)
            if inside != was_inside:
                print(f"[{name}] Lidar avoidance {'ENABLED (inside geofence)' if inside else 'DISABLED (outside geofence)'}")
                was_inside = inside
            distances = to_obstacle_distance_cm(sectors[name].get()) if inside else no_obstacles
            link.mav.obstacle_distance_send(
                int(time.time() * 1e6),
                mavutil.mavlink.MAV_DISTANCE_SENSOR_LASER,
                distances, 0, OA_MIN_RANGE_CM, OA_MAX_RANGE_CM,
                increment_f=SECTOR_DEG,
                frame=mavutil.mavlink.MAV_FRAME_BODY_FRD)
            while link.recv_msg() is not None:   # drain telemetry so the socket doesn't back up
                pass
        except Exception:
            traceback.print_exc()
        time.sleep(FEED_PERIOD_S)


# ── 2. steer grid_server's position targets around obstacles ────────────
_original_send_pos = gs.send_pos
_last_state = {}


def drone_name_for(conn):
    for key, c in list(gs.mav.items()):
        if c is conn:
            return f'drone{key[1:]}'
    return None


def avoiding_target(name, t_lat, t_lon, alt):
    """Return (lat, lon) to actually send this cycle."""
    pos = gs.drones.get(name)
    heading = gs.drone_heading.get(name)
    if (pos is None or heading is None
            or gs.drone_alt.get(name, 0.0) < MIN_AVOID_ALT_FRACTION * alt
            or not drone_in_geofence(name)):
        return t_lat, t_lon

    lat, lon = pos
    dist = fm.haversine_m(lat, lon, t_lat, t_lon)
    if dist < fm.ARRIVAL_RADIUS_M:
        return t_lat, t_lon

    desired = (fm.bearing_deg(lat, lon, t_lat, t_lon) - heading) % 360.0
    safe = fm.choose_heading(sectors[name].get(), desired)

    if safe is None:
        state = 'boxed in on all sides -- holding position'
        result = (lat, lon)
    elif safe == desired:
        state = None
        result = (t_lat, t_lon)
    else:
        state = 'obstacle ahead -- detouring'
        result = fm.project(lat, lon, (safe + heading) % 360.0, min(fm.STEP_DISTANCE_M, dist))

    if state != _last_state.get(name):
        print(f"[{name}] {state or 'path clear -- back on course'}")
        _last_state[name] = state
    return result


def send_pos_with_avoidance(drone, lat, lon, alt):
    name = drone_name_for(drone)
    if name in sectors:
        try:
            lat, lon = avoiding_target(name, lat, lon, alt)
        except Exception:
            traceback.print_exc()
    _original_send_pos(drone, lat, lon, alt)


# grid_server's mission / RTL / battery-swap loops look send_pos up as a
# module global on every call, so rebinding it here reroutes all of them.
gs.send_pos = send_pos_with_avoidance


if __name__ == '__main__':
    import signal
    import sys
    signal.signal(signal.SIGINT, lambda s, f: sys.exit(0))

    for i in range(gs.NUM_DRONES):
        threading.Thread(target=run_lidar_feed, args=(i,), daemon=True).start()
    gs.app.run(port=gs.WEB_PORT, debug=False, use_reloader=False, threaded=True)
