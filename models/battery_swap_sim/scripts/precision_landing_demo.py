#!/usr/bin/env python3
"""Precision-landing demo on the battery-swap pad: GPS prior + ArUco vision + heading lock.

  1. while still sitting on the pad, record the landing reference:
       - the pad's GPS / local position     (the marker's "GPS location"; or give --marker-lat/--marker-lon)
       - the heading the drone has when it sits square on the pad (psi0)
       - where the marker appears in the landing camera (pixel offset + rotation)
  2. take off (GUIDED) and fly forward, so the marker is out of sight
  3. fly back to the marker's GPS position at a low approach altitude  -- coarse, GPS-level
  4. precision descent, run from this script in GUIDED:
       - every camera frame turns the marker's pixel offset into metres (marker size gives the
         range, the drone's attitude at that instant removes the tilt) and into a corrected
         landing point in NED; GPS prior and vision are blended, vision outliers far from the
         GPS prior are rejected
       - heading is held at psi0 the whole flight; close to the pad the marker's rotation in the
         image fine-tunes it, so the drone comes down square to the clamps
       - it only steps down while centred and square; marker lost -> hold, then climb back
  5. the last ~12 cm: LAND (keeps the heading), then reports centring and heading error
  6. battery swap: start the conveyors (start_conveyors.sh), then run swap_battery.sh
     (gates open, clamps, push the fresh pack in, release); skip with --no-swap
  7. take off again with the fresh battery and hover at --alt (GUIDED, same heading)
     -- only if the swap script finished cleanly, so it never pulls against closed clamps

Why not just LAND + ArduPilot PLND (the previous version): GUIDED goto without a yaw turns the
nose towards the direction of travel, and LAND keeps whatever heading it arrives with -> the drone
landed rotated. ArduPilot's own PLND can still be fed during the final LAND with --ap-plnd.

Setup (three terminals, same GZ_PARTITION everywhere if you use one):
  gz sim -v4 -r worlds/battery_swap.sdf                  (with GZ_SIM_RESOURCE_PATH set, see README)
  sim_vehicle.py -v ArduCopter -f gazebo-iris --model JSON --console --map
  ~/venv-ardupilot/bin/python scripts/precision_landing_demo.py

Camera conventions (measured in the sim): /landing_cam/image looks straight down,
image up = drone forward, image right = drone right; yawing the drone CCW (seen from above)
rotates the marker clockwise in the image.
"""

import os
os.environ.setdefault('MAVLINK20', '1')   # LANDING_TARGET extension fields

import argparse
import bisect
import collections
import math
import pathlib
import subprocess
import threading
import time

import cv2
import numpy as np
from pymavlink import mavutil

import gz.transport13 as transport
from gz.msgs10.image_pb2 import Image

# must match the model (tools/build.py): marker on the pad, camera under the tray
MARKER_ID = 10
MARKER_SIZE_M = 0.10                  # black square edge
CAM_HFOV_RAD = 1.6
# camera position relative to the drone's centre, ArduPilot body frame FRD (x fwd, y right, z down).
# Model (FLU): (0, -0.02, -0.107)  ->  FRD: (0, +0.02, +0.107)
CAM_POS_FRD = (0.0, 0.02, 0.107)

# SET_POSITION_TARGET_LOCAL_NED: use position + yaw, ignore velocity, accel, yaw rate
POS_YAW_MASK = (0b111 << 3) | (0b111 << 6) | (1 << 11)
EARTH_M_PER_DEG = 111319.5


def wrap(a):
    """Wrap an angle to [-pi, pi)."""
    return (a + math.pi) % (2 * math.pi) - math.pi


# ── ArUco detection on the gz camera stream ─────────────────────────────
Detection = collections.namedtuple('Detection', 't u v angle side ax ay distance')


class MarkerTracker:
    """Keeps the latest detection of one marker: pixel centre, in-image rotation (rad, +
    = clockwise on screen), side length (px), angular offsets from the image centre (rad) and
    the range along the optical axis (m, from the marker's known size)."""

    def __init__(self, topic, marker_id, marker_size_m, hfov_rad):
        self.marker_id = marker_id
        self.marker_size_m = marker_size_m
        self.hfov = hfov_rad
        self.f = self.cx = self.cy = None
        self._lock = threading.Lock()
        self._last = None
        self.frames = 0
        self._detector = cv2.aruco.ArucoDetector(
            cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50),
            cv2.aruco.DetectorParameters())
        self._node = transport.Node()
        if not self._node.subscribe(Image, topic, self._on_image):
            raise RuntimeError(f"cannot subscribe to {topic}")

    def _on_image(self, msg: Image):
        # gz-transport swallows exceptions raised in callbacks, so catch and report
        try:
            t = time.time()
            self.frames += 1
            w, h = msg.width, msg.height
            self.f = (w / 2) / math.tan(self.hfov / 2)             # square pixels: fx == fy
            self.cx, self.cy = w / 2, h / 2
            rgb = np.frombuffer(msg.data, dtype=np.uint8).reshape(h, w, 3)
            corners, ids, _ = self._detector.detectMarkers(cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY))
            if ids is None:
                return
            for c, i in zip(corners, ids.ravel()):
                if i != self.marker_id:
                    continue
                pts = c[0]
                u, v = (float(x) for x in pts.mean(axis=0))
                # corner 0 -> 1 is the marker's top edge; its direction gives the rotation
                angle = math.atan2(pts[1][1] - pts[0][1], pts[1][0] - pts[0][0])
                side = float(np.mean([np.linalg.norm(pts[k] - pts[(k + 1) % 4]) for k in range(4)]))
                det = Detection(t, u, v, angle, side,
                                math.atan((u - self.cx) / self.f),     # + = marker right of centre
                                math.atan((v - self.cy) / self.f),     # + = marker below centre (= behind)
                                self.marker_size_m * self.f / side)
                with self._lock:
                    self._last = det
                return
        except Exception as e:                                         # noqa: BLE001
            print(f"[camera] {e!r}")

    def latest(self, max_age_s=0.3):
        with self._lock:
            if self._last and time.time() - self._last.t <= max_age_s:
                return self._last
        return None


# ── MAVLink: one connection, one reader thread, sends serialised with a lock ──
Pose = collections.namedtuple('Pose', 't n e d roll pitch yaw')


class Vehicle:
    def __init__(self, url):
        self.url = url
        self.lock = threading.Lock()
        self.m = None
        self._reader = None
        self.connect()

    # -- connection / reader --
    def connect(self):
        if self._reader:
            self._stop.set()
            self._reader.join()
        if self.m is not None:
            self.m.close()          # free the UDP port before listening on it again (after a reboot)
        self.m = mavutil.mavlink_connection(self.url, source_system=250)
        print(f"waiting for heartbeat on {self.url} ...")
        self.m.wait_heartbeat()
        print(f"connected to system {self.m.target_system}")
        self.msgs = {}
        self.params = {}
        self.history = collections.deque(maxlen=200)          # Pose, ~10 s at 20 Hz
        self._att = None
        self._stop = threading.Event()
        self._reader = threading.Thread(target=self._read, daemon=True)
        self._reader.start()
        for msg_id, hz in ((mavutil.mavlink.MAVLINK_MSG_ID_LOCAL_POSITION_NED, 20),
                           (mavutil.mavlink.MAVLINK_MSG_ID_ATTITUDE, 30),
                           (mavutil.mavlink.MAVLINK_MSG_ID_GLOBAL_POSITION_INT, 5),
                           (mavutil.mavlink.MAVLINK_MSG_ID_EXTENDED_SYS_STATE, 2)):
            self.command(mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, msg_id, int(1e6 / hz))

    def _read(self):
        while not self._stop.is_set():
            try:
                msg = self.m.recv_match(blocking=True, timeout=0.5)
            except Exception:                                        # noqa: BLE001  (socket closed)
                continue
            if msg is None or msg.get_srcSystem() != self.m.target_system:
                continue
            kind = msg.get_type()
            self.msgs[kind] = msg
            if kind == 'STATUSTEXT':
                print(f"  AP: {msg.text}")
            elif kind == 'PARAM_VALUE':
                self.params[msg.param_id] = msg.param_value
            elif kind == 'ATTITUDE':
                self._att = msg
            elif kind == 'LOCAL_POSITION_NED' and self._att is not None:
                a = self._att
                self.history.append(Pose(time.time(), msg.x, msg.y, msg.z, a.roll, a.pitch, a.yaw))

    def pose(self, max_age_s=1.0):
        if self.history and time.time() - self.history[-1].t <= max_age_s:
            return self.history[-1]
        return None

    def pose_at(self, t):
        """The logged pose closest to wall-clock time t (to pair camera frames with attitude)."""
        hist = list(self.history)
        if not hist:
            return None
        i = bisect.bisect_left([p.t for p in hist], t)
        cands = hist[max(0, i - 1):i + 1]
        return min(cands, key=lambda p: abs(p.t - t))

    def wait_for(self, cond, timeout, what, poll=0.05):
        end = time.time() + timeout
        while time.time() < end:
            r = cond()
            if r:
                return r
            time.sleep(poll)
        raise SystemExit(f"timed out waiting for: {what}")

    # -- commands --
    def command(self, cmd, *params):
        p = list(params) + [0] * (7 - len(params))
        with self.lock:
            self.m.mav.command_long_send(self.m.target_system, self.m.target_component, cmd, 0, *p)

    def get_param(self, name, timeout=5):
        self.params.pop(name, None)
        end = time.time() + timeout
        while time.time() < end:
            with self.lock:
                self.m.mav.param_request_read_send(self.m.target_system, self.m.target_component,
                                                   name.encode(), -1)
            t = time.time() + 1
            while time.time() < t:
                if name in self.params:
                    return self.params[name]
                time.sleep(0.05)
        return None

    def set_param(self, name, value):
        self.params.pop(name, None)
        with self.lock:
            self.m.mav.param_set_send(self.m.target_system, self.m.target_component, name.encode(),
                                      float(value), mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
        end = time.time() + 3
        while time.time() < end and name not in self.params:
            time.sleep(0.05)
        return self.params.get(name)

    def set_mode(self, mode, timeout=5):
        mode_id = self.m.mode_mapping()[mode]
        end = time.time() + timeout
        while time.time() < end:
            with self.lock:
                self.m.mav.set_mode_send(self.m.target_system,
                                         mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, mode_id)
            t = time.time() + 1
            while time.time() < t:
                if self.m.flightmode == mode:
                    return True
                time.sleep(0.05)
        return False

    def armed(self):
        return self.m.motors_armed()

    def goto(self, n, e, d, yaw):
        """GUIDED position target in local NED with an explicit heading (rad)."""
        with self.lock:
            self.m.mav.set_position_target_local_ned_send(
                0, self.m.target_system, self.m.target_component,
                mavutil.mavlink.MAV_FRAME_LOCAL_NED, POS_YAW_MASK,
                n, e, d, 0, 0, 0, 0, 0, 0, yaw, 0)

    def landing_target(self, det, f):
        size = 2 * math.atan(det.side / 2 / f)                 # angular size of the marker
        with self.lock:
            self.m.mav.landing_target_send(
                int(time.time() * 1e6), 0, mavutil.mavlink.MAV_FRAME_BODY_FRD,
                det.ax, det.ay, det.distance, size, size)


# ── setup ────────────────────────────────────────────────────────────────
def configure(vehicle, keep_prx, ap_plnd):
    """Set params; reboot if a boot-time one changed."""
    wanted = []
    if ap_plnd:
        wanted += [('PLND_ENABLED', 1, True), ('PLND_TYPE', 1, True),        # 1 = MAVLink (companion)
                   ('PLND_CAM_POS_X', CAM_POS_FRD[0], False),
                   ('PLND_CAM_POS_Y', CAM_POS_FRD[1], False),
                   ('PLND_CAM_POS_Z', CAM_POS_FRD[2], False)]
    if not keep_prx:
        # A PRX1_TYPE left at 2 by the lidar scripts blocks arming here ("PRX1: No Data"):
        # nothing feeds proximity data in this demo.
        wanted.append(('PRX1_TYPE', 0, True))
    reboot = False
    for name, value, needs_reboot in wanted:
        cur = vehicle.get_param(name)
        if cur is None:
            print(f"  {name}: not found (old firmware?)")
            continue
        if abs(cur - value) > 1e-4:
            new = vehicle.set_param(name, value)
            print(f"  {name}: {cur:g} -> {new}")
            reboot |= needs_reboot
        else:
            print(f"  {name}: {cur:g} (ok)")
    if reboot:
        print("rebooting the autopilot so the boot-time params take effect ...")
        vehicle.command(mavutil.mavlink.MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN, 1)
        time.sleep(8)
        vehicle.connect()


def arm(vehicle, timeout=90):
    """Arm in GUIDED, retrying until the EKF / pre-arm checks are happy."""
    end = time.time() + timeout
    while time.time() < end:
        vehicle.set_mode('GUIDED')
        vehicle.command(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1)
        t = time.time() + 3
        while time.time() < t:
            if vehicle.armed():
                print("armed")
                return
            time.sleep(0.1)
    raise SystemExit("could not arm -- see the AP: messages above")


class Reference:
    """What 'landed correctly' looks like, recorded while sitting on the pad before take-off."""

    def __init__(self, vehicle, tracker, args):
        p = vehicle.wait_for(vehicle.pose, 15, "LOCAL_POSITION_NED + ATTITUDE (is the EKF running?)")
        g = vehicle.wait_for(lambda: vehicle.msgs.get('GLOBAL_POSITION_INT'), 10, "GLOBAL_POSITION_INT")
        self.n, self.e, self.d, self.yaw = p.n, p.e, p.d, p.yaw
        self.lat, self.lon = g.lat / 1e7, g.lon / 1e7

        # the marker's GPS location -> local NED landing point
        if args.marker_lat is not None and args.marker_lon is not None:
            dn = (args.marker_lat - self.lat) * EARTH_M_PER_DEG
            de = (args.marker_lon - self.lon) * EARTH_M_PER_DEG * math.cos(math.radians(self.lat))
            self.marker_lat, self.marker_lon = args.marker_lat, args.marker_lon
            self.land_n, self.land_e = self.n + dn, self.e + de
        else:
            self.marker_lat, self.marker_lon = self.lat, self.lon
            self.land_n, self.land_e = self.n, self.e
        if args.marker_heading is not None:
            self.yaw = math.radians(args.marker_heading)

        # how the marker looks from a correctly landed drone
        det = None
        end = time.time() + 5
        while det is None and time.time() < end:
            det = tracker.latest(0.5)
            time.sleep(0.1)
        if det:
            f = tracker.f
            self.range = det.distance
            self.angle = det.angle
            # camera->marker offset when landed, metres (forward, right)
            self.fwd = -(det.v - tracker.cy) * det.distance / f
            self.right = (det.u - tracker.cx) * det.distance / f
            self.seen = True
        else:
            print("  WARNING: marker not visible from the pad -- assuming it is centred under the camera "
                  "and square to the drone")
            self.range, self.angle, self.fwd, self.right, self.seen = 0.075, 0.0, 0.0, 0.0, False

    def __str__(self):
        return (f"pad / marker: lat {self.marker_lat:.7f} lon {self.marker_lon:.7f}  "
                f"(local N {self.land_n:+.2f} E {self.land_e:+.2f})\n"
                f"  landing heading {math.degrees(self.yaw) % 360:.1f} deg\n"
                f"  marker from the pad: {'seen' if self.seen else 'NOT seen'}, range {self.range * 100:.1f} cm, "
                f"offset fwd {self.fwd * 1000:+.0f} mm right {self.right * 1000:+.0f} mm, "
                f"rotation {math.degrees(self.angle):+.1f} deg")


# ── the precision descent ────────────────────────────────────────────────
def marker_fix(det, pose, ref, tracker):
    """One camera frame -> (landing point N, E, heading the marker asks for).
    pose is the drone's pose when the frame was taken."""
    # angles from the image centre, drone-level frame: undo the tilt
    #   nose up (pitch > 0) makes the camera look forward, so ground points slide back in the image
    #   right wing down (roll > 0) makes it look left, so ground points slide right
    fwd_ang = math.atan(-(det.v - tracker.cy) / tracker.f) + pose.pitch
    right_ang = math.atan((det.u - tracker.cx) / tracker.f) - pose.roll
    height = det.distance * math.cos(pose.roll) * math.cos(pose.pitch)
    fwd = height * math.tan(fwd_ang) - ref.fwd             # how far the drone still has to move
    right = height * math.tan(right_ang) - ref.right
    c, s = math.cos(pose.yaw), math.sin(pose.yaw)
    n = pose.n + fwd * c - right * s
    e = pose.e + fwd * s + right * c
    # marker rotated clockwise on screen  <=>  drone rotated CCW (heading decreased) vs. reference
    heading = wrap(pose.yaw + (det.angle - ref.angle))
    return n, e, heading


def precision_descent(vehicle, tracker, ref, args):
    """GUIDED descent onto the marker. Returns when it is time to switch to LAND."""
    tgt_n, tgt_e = ref.land_n + args.gps_error * -math.sin(ref.yaw), ref.land_e + args.gps_error * math.cos(ref.yaw)
    prior_n, prior_e = tgt_n, tgt_e            # where GPS says the marker is
    yaw_cmd = ref.yaw
    h_cmd = args.approach_alt                  # height above the landed position
    last_t = 0.0
    vision_fixes = 0
    last_print = 0.0
    start = time.time()
    dt = 0.05

    while True:
        now = time.time()
        p = vehicle.pose()
        if p is None:
            time.sleep(dt)
            continue
        h = ref.d - p.d                          # EKF height above the landed position
        det = tracker.latest(0.3)

        if det and det.t != last_t:
            last_t = det.t
            fix_pose = vehicle.pose_at(det.t) or p
            vn, ve, vyaw = marker_fix(det, fix_pose, ref, tracker)
            if math.hypot(vn - prior_n, ve - prior_e) > args.max_gps_disagreement:
                print(f"      vision fix {math.hypot(vn - prior_n, ve - prior_e):.1f} m from the GPS "
                      f"position -- ignored")
            else:
                a = 1.0 if vision_fixes == 0 else 0.4
                tgt_n += a * (vn - tgt_n)
                tgt_e += a * (ve - tgt_e)
                vision_fixes += 1
                # the marker's rotation is only trustworthy once it is a decent size in the image
                if det.side >= 40:
                    yaw_cmd = wrap(yaw_cmd + 0.3 * wrap(vyaw - yaw_cmd))

        seen_recently = det is not None
        lost_for = now - last_t if last_t else now - start
        h_now = (det.distance - ref.range) if seen_recently else h
        err = math.hypot(tgt_n - p.n, tgt_e - p.e)
        yaw_err = wrap(yaw_cmd - p.yaw)
        tol = max(args.land_tol, 0.06 * h_now)

        if seen_recently:
            if err < tol and abs(yaw_err) < math.radians(5):
                rate = 0.30 if h_now > 0.6 else 0.12
                h_cmd = max(args.land_at - 0.05, h_cmd - rate * dt)
            if (h_now <= args.land_at and err <= args.land_tol
                    and abs(yaw_err) <= math.radians(args.yaw_tol)):
                vehicle.goto(tgt_n, tgt_e, ref.d - h_now, yaw_cmd)
                return tgt_n, tgt_e, yaw_cmd
        elif lost_for > 4 and h_cmd < args.approach_alt:
            # lost it: climb back so the marker comes into view again (over the best estimate)
            h_cmd = min(args.approach_alt, h_cmd + 0.3 * dt)

        vehicle.goto(tgt_n, tgt_e, ref.d - h_cmd, yaw_cmd)

        if now - last_print > 1.0:
            last_print = now
            seen = (f"marker {det.side:4.0f}px rot {math.degrees(det.angle - ref.angle):+5.1f}deg"
                    if seen_recently else f"marker not in view ({lost_for:.0f}s)")
            print(f"      h {h_now:5.2f} m (cmd {h_cmd:4.2f})  off target {err * 100:5.1f} cm  "
                  f"yaw err {math.degrees(yaw_err):+5.1f} deg  {seen}  "
                  f"GPS->vision shift {math.hypot(tgt_n - prior_n, tgt_e - prior_e) * 100:.0f} cm")
        if now - start > args.descent_timeout:
            print("      WARNING: precision descent timed out -- landing where it is")
            return tgt_n, tgt_e, yaw_cmd
        time.sleep(dt)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--connect', default='udp:127.0.0.1:14550', help='MAVLink connection (default: %(default)s)')
    ap.add_argument('--camera-topic', default='/landing_cam/image')
    ap.add_argument('--alt', type=float, default=3.0, help='take-off / cruise altitude, m (default 3)')
    ap.add_argument('--forward', type=float, default=4.0, help='distance flown forward before the approach, m (default 4)')
    ap.add_argument('--approach-alt', type=float, default=1.5,
                    help='height above the pad where the vision descent starts, m (default 1.5)')
    ap.add_argument('--marker-lat', type=float, help="marker's latitude (default: where the drone starts)")
    ap.add_argument('--marker-lon', type=float, help="marker's longitude (default: where the drone starts)")
    ap.add_argument('--marker-heading', type=float,
                    help='heading to land with, deg (default: the heading the drone has on the pad at start)')
    ap.add_argument('--gps-error', type=float, default=0.0,
                    help='deliberate error in the GPS approach point, m sideways, to watch vision correct it '
                         '(default 0)')
    ap.add_argument('--max-gps-disagreement', type=float, default=3.0,
                    help='ignore vision fixes further than this from the GPS position, m (default 3)')
    ap.add_argument('--land-at', type=float, default=0.12,
                    help='height above the pad at which to hand over to LAND, m (default 0.12)')
    ap.add_argument('--land-tol', type=float, default=0.02,
                    help='horizontal error allowed at hand-over, m (default 0.02: the clamps need ~2 cm)')
    ap.add_argument('--yaw-tol', type=float, default=2.0, help='heading error allowed at hand-over, deg (default 2)')
    ap.add_argument('--descent-timeout', type=float, default=120.0, help='s (default 120)')
    ap.add_argument('--ap-plnd', action='store_true',
                    help="also feed ArduPilot's own precision landing (PLND, LANDING_TARGET) during the final LAND")
    ap.add_argument('--keep-prx', action='store_true', help="don't touch PRX1_TYPE")
    ap.add_argument('--no-swap', action='store_true',
                    help='stop after landing (no conveyors, no battery swap, no second take-off)')
    ap.add_argument('--conveyor-speed', type=float, default=0.8, help='belt speed for start_conveyors.sh, m/s (default 0.8)')
    ap.add_argument('--swap-timeout', type=float, default=600.0, help='max time for swap_battery.sh, s (default 600)')
    args = ap.parse_args()

    tracker = MarkerTracker(args.camera_topic, MARKER_ID, MARKER_SIZE_M, CAM_HFOV_RAD)
    vehicle = Vehicle(args.connect)

    print("configuring ...")
    configure(vehicle, args.keep_prx, args.ap_plnd)

    # 1. landing reference, while still on the pad
    ref = Reference(vehicle, tracker, args)
    print(f"[1/7] landing reference recorded\n  {ref}")

    # 2. take off + forward, nose locked to the landing heading the whole time
    print(f"[2/7] take off to {args.alt} m, then {args.forward} m forward")
    arm(vehicle)
    vehicle.command(mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, args.alt)
    vehicle.wait_for(lambda: (p := vehicle.pose()) and ref.d - p.d >= 0.9 * args.alt, 60, "take-off altitude")
    fn = ref.n + args.forward * math.cos(ref.yaw)
    fe = ref.e + args.forward * math.sin(ref.yaw)
    vehicle.goto(fn, fe, ref.d - args.alt, ref.yaw)
    vehicle.wait_for(lambda: (p := vehicle.pose()) and math.hypot(p.n - fn, p.e - fe) < 0.2, 60, "forward point")
    time.sleep(1)

    # 3. back to the marker's GPS position, then down to the approach height
    an = ref.land_n - args.gps_error * math.sin(ref.yaw)
    ae = ref.land_e + args.gps_error * math.cos(ref.yaw)
    print("[3/7] fly to the marker's GPS position"
          + (f" (with a deliberate {args.gps_error} m error)" if args.gps_error else ""))
    vehicle.goto(an, ae, ref.d - args.alt, ref.yaw)
    vehicle.wait_for(lambda: (p := vehicle.pose()) and math.hypot(p.n - an, p.e - ae) < 0.2, 60, "above the pad")
    vehicle.goto(an, ae, ref.d - args.approach_alt, ref.yaw)
    vehicle.wait_for(lambda: (p := vehicle.pose()) and abs(ref.d - p.d - args.approach_alt) < 0.1, 30,
                     "approach height")

    # 4. vision-guided descent
    print("[4/7] precision descent (GPS prior + marker, heading locked)")
    tn, te, tyaw = precision_descent(vehicle, tracker, ref, args)

    # 5. touch down
    stop = threading.Event()
    if args.ap_plnd:
        def feed():
            while not stop.is_set():
                det = tracker.latest()
                if det:
                    vehicle.landing_target(det, tracker.f)
                time.sleep(1 / 15)
        threading.Thread(target=feed, daemon=True).start()
    print("[5/7] LAND (heading is held)")
    vehicle.set_mode('LAND')
    vehicle.wait_for(lambda: not vehicle.armed(), 60, "touch-down and disarm", poll=0.2)
    stop.set()
    time.sleep(1.5)

    # result
    p = vehicle.pose()
    det = tracker.latest(2.0)
    print("landed and disarmed")
    if p:
        print(f"  EKF: {math.hypot(p.n - ref.land_n, p.e - ref.land_e) * 100:.1f} cm from the marker's "
              f"GPS position, heading error {math.degrees(wrap(p.yaw - ref.yaw)):+.1f} deg")
    if det and ref.seen:
        f = tracker.f
        dfwd = -(det.v - tracker.cy) * det.distance / f - ref.fwd
        dright = (det.u - tracker.cx) * det.distance / f - ref.right
        print(f"  camera vs. the start: marker off by fwd {dfwd * 1000:+.0f} mm, right {dright * 1000:+.0f} mm, "
              f"rotation {math.degrees(wrap(det.angle - ref.angle)):+.1f} deg")

    if args.no_swap:
        return

    # 6. battery swap: conveyors on, then the swap sequence (both scripts sit next to this one and
    #    inherit this shell's environment, so GZ_PARTITION etc. match the running sim)
    here = pathlib.Path(__file__).resolve().parent
    print(f"[6/7] battery swap: conveyors on at {args.conveyor_speed} m/s, then swap_battery.sh")
    r = subprocess.run(['bash', str(here / 'start_conveyors.sh'), str(args.conveyor_speed)], timeout=60)
    if r.returncode != 0:
        raise SystemExit(f"start_conveyors.sh failed (exit {r.returncode}) -- not swapping, drone stays landed")
    t0 = time.time()
    try:
        r = subprocess.run(['bash', str(here / 'swap_battery.sh')], timeout=args.swap_timeout)
    except subprocess.TimeoutExpired:
        raise SystemExit(f"swap_battery.sh still running after {args.swap_timeout:.0f} s -- stopped it; "
                         "drone stays landed (check the clamps before flying)")
    if r.returncode != 0:
        raise SystemExit(f"swap_battery.sh failed (exit {r.returncode}) -- drone stays landed "
                         "(the clamps may still be closed)")
    print(f"      swap done in {time.time() - t0:.0f} s")

    # 7. take off again with the fresh pack, same heading, hover above the pad
    print(f"[7/7] take off again to {args.alt} m")
    arm(vehicle)
    vehicle.command(mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, args.alt)
    vehicle.wait_for(lambda: (p := vehicle.pose()) and ref.d - p.d >= 0.9 * args.alt, 60, "take-off altitude")
    p = vehicle.pose()
    vehicle.goto(p.n, p.e, ref.d - args.alt, ref.yaw)
    


if __name__ == '__main__':
    main()
