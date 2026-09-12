from pymavlink import mavutil

d1 = mavutil.mavlink_connection('udp:127.0.0.1:14550')
d2 = mavutil.mavlink_connection('udp:127.0.0.1:14560')

d1.wait_heartbeat()
d2.wait_heartbeat()
print("Both drones connected")

while True:
    for name, drone in [("Drone1", d1), ("Drone2", d2)]:
        msg = drone.recv_match(type='GLOBAL_POSITION_INT', blocking=True, timeout=2)
        if msg:
            print(f"{name} -> lat: {msg.lat/1e7:.7f}  lon: {msg.lon/1e7:.7f}")
