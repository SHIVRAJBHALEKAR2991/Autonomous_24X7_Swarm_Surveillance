from pymavlink import mavutil
import time

d1 = mavutil.mavlink_connection('udp:127.0.0.1:14550')
d2 = mavutil.mavlink_connection('udp:127.0.0.1:14560')

d1.wait_heartbeat()
d2.wait_heartbeat()
print("Connected")

def send_cmd(drone, cmd, p1=0, p2=0, p3=0, p4=0, p5=0, p6=0, p7=0):
    drone.mav.command_long_send(drone.target_system, drone.target_component,
        cmd, 0, p1, p2, p3, p4, p5, p6, p7)

# Arm drone 2
d2.set_mode('GUIDED')
time.sleep(1)
send_cmd(d2, mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1)
print("Arming drone 2...")
time.sleep(3)

# Takeoff drone 2 to 10m
send_cmd(d2, mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, p7=10)
print("Drone 2 taking off...")
time.sleep(5)

print("Following drone 1...")
while True:
    msg = d1.recv_match(type='GLOBAL_POSITION_INT', blocking=True, timeout=1)
    if not msg:
        continue

    d2.mav.set_position_target_global_int_send(
        0, d2.target_system, d2.target_component,
        mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
        0b0000111111111000,
        msg.lat, msg.lon, msg.relative_alt / 1000.0,
        0, 0, 0, 0, 0, 0, 0, 0
    )
    print(f"D1: {msg.lat/1e7:.7f}, {msg.lon/1e7:.7f}, alt={msg.relative_alt/1000:.1f}m")
    time.sleep(0.05)
