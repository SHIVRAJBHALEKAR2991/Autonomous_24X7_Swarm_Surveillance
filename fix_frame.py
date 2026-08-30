#!/usr/bin/env python3
# Usage: ./fix_frame.py <num_drones>
# Connects to each SITL instance and force-sets FRAME_CLASS/FRAME_TYPE,
# then reboots it so the change takes effect. Run this after start_mavlink.sh
# once all drones have come up, if you see "Check frame class and type".

import sys, time
from pymavlink import mavutil

N = int(sys.argv[1]) if len(sys.argv) > 1 else 2
BASE_PORT = 14550
PORT_STEP = 10

FRAME_CLASS = 1  # Quad
FRAME_TYPE  = 1  # X

for i in range(N):
    port = BASE_PORT + i * PORT_STEP
    print(f"Connecting drone{i+1} on port {port}...")
    conn = mavutil.mavlink_connection(f'udp:127.0.0.1:{port}')
    conn.wait_heartbeat()
    print(f"  drone{i+1} connected, setting FRAME_CLASS={FRAME_CLASS} FRAME_TYPE={FRAME_TYPE}")

    conn.mav.param_set_send(conn.target_system, conn.target_component,
        b'FRAME_CLASS', float(FRAME_CLASS), mavutil.mavlink.MAV_PARAM_TYPE_INT32)
    time.sleep(0.3)
    conn.mav.param_set_send(conn.target_system, conn.target_component,
        b'FRAME_TYPE', float(FRAME_TYPE), mavutil.mavlink.MAV_PARAM_TYPE_INT32)
    time.sleep(0.3)

    print(f"  rebooting drone{i+1}...")
    conn.mav.command_long_send(conn.target_system, conn.target_component,
        mavutil.mavlink.MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN, 0, 1, 0, 0, 0, 0, 0, 0)

print("Done. Wait a few seconds for reboots to complete.")
