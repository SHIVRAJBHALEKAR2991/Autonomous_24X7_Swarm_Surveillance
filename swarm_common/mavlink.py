"""Shared MAVLink flight primitives for the reactive-local-planner mission scripts.

Needs MAVLINK20=1 in the environment (for obstacle_distance_send's extra
fields) -- set via os.environ.setdefault('MAVLINK20', '1') before pymavlink
is imported anywhere in the process.
"""

import threading
import time

from pymavlink import mavutil

N_SECTORS = 72
SECTOR_DEG = 360.0 / N_SECTORS


class VehicleState:
    """Keeps the vehicle's last-known lat/lon/heading/altitude fresh via a
    background thread reading GLOBAL_POSITION_INT."""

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


def rtl(conn):
    conn.mav.command_long_send(conn.target_system, conn.target_component,
        mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH, 0, 0, 0, 0, 0, 0, 0, 0)


def yaw_relative(conn, relative_deg, yaw_rate_deg_s=30.0):
    """Turn relative_deg from the current heading (positive = clockwise)."""
    conn.mav.command_long_send(conn.target_system, conn.target_component,
        mavutil.mavlink.MAV_CMD_CONDITION_YAW, 0,
        abs(relative_deg), yaw_rate_deg_s, 1 if relative_deg >= 0 else -1, 1, 0, 0, 0)


def start_prx_keepalive(connection_str, source_system):
    """PRX1_TYPE may still be set to MAVLink from an earlier session, which
    blocks arming on 'PRX1: No Data' unless something feeds it -- send a
    permanent 'no obstacles' reading (real avoidance is each script's own
    local planner, see swarm_common.lidar.choose_heading). Own connection,
    since sharing one across threads broke silently in grid_server_obs.py."""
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
