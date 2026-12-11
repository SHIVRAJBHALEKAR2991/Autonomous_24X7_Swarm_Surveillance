"""Generates the battery-swap station, payload tray and battery as SDF + GLB.
All geometry is defined once here (metres, Z-up, Gazebo frames) and emitted to both formats.
"""
import math, os, sys, copy
import numpy as np
import trimesh
from trimesh.transformations import euler_matrix
from trimesh.visual.material import PBRMaterial

OUT = sys.argv[1]
IRIS_MODELS = sys.argv[2]          # path to ardupilot_gazebo/models (for assembly preview only)
USER_DRONE_SDF = sys.argv[3]

# ---------------------------------------------------------------- materials
MAT = {
    # name: (rgba, metalness, roughness, emissive rgb or None)
    "deck":     ((0.16, 0.17, 0.19, 1), 0.1, 0.85, None),
    "pad":      ((0.30, 0.31, 0.34, 1), 0.1, 0.7, None),
    "white":    ((0.95, 0.95, 0.95, 1), 0.0, 0.5, None),
    "frame":    ((0.10, 0.11, 0.13, 1), 0.4, 0.5, None),
    "alu":      ((0.72, 0.74, 0.77, 1), 0.9, 0.3, None),
    "orange":   ((1.00, 0.42, 0.05, 1), 0.2, 0.45, None),
    "acrylic":  ((0.75, 0.90, 1.00, 0.30), 0.0, 0.05, None),
    "carbon":   ((0.05, 0.05, 0.06, 1), 0.3, 0.35, None),
    "rubber":   ((0.03, 0.03, 0.03, 1), 0.0, 0.9, None),
    "battery":  ((0.12, 0.12, 0.14, 1), 0.3, 0.4, None),
    "green":    ((0.10, 0.75, 0.35, 1), 0.1, 0.4, None),
    "copper":   ((0.85, 0.50, 0.25, 1), 1.0, 0.25, None),
    "belt":     ((0.07, 0.07, 0.08, 1), 0.0, 0.9, None),
    "cyan_led": ((0.0, 0.85, 1.0, 1), 0.0, 0.3, (0.0, 0.7, 0.9)),
    "green_led":((0.1, 1.0, 0.3, 1), 0.0, 0.3, (0.1, 0.9, 0.2)),
    "red_led":  ((1.0, 0.1, 0.05, 1), 0.0, 0.3, (0.9, 0.05, 0.02)),
}

def P(kind, dims, xyz=(0, 0, 0), rpy=(0, 0, 0), mat="alu", collide=False, mu=None, vis=True):
    return dict(kind=kind, dims=dims, xyz=xyz, rpy=rpy, mat=mat, collide=collide, mu=mu, vis=vis)

def box(size, xyz=(0, 0, 0), rpy=(0, 0, 0), **k):  return P("box", size, xyz, rpy, **k)
def cyl(r, l, xyz=(0, 0, 0), rpy=(0, 0, 0), **k):   return P("cyl", (r, l), xyz, rpy, **k)
def col(size, xyz, rpy=(0, 0, 0), mu=None):         return P("box", size, xyz, rpy, collide=True, mu=mu, vis=False)

f = lambda v: " ".join(f"{x:.5g}" for x in v)

# ---------------------------------------------------------------- SDF emit
def sdf_material(m):
    rgba, metal, rough, emis = MAT[m]
    amb = [c * 0.45 for c in rgba[:3]] + [rgba[3]]
    s = f"<material><ambient>{f(amb)}</ambient><diffuse>{f(rgba)}</diffuse>"
    s += f"<specular>{f([0.4 + 0.5 * metal] * 3 + [1])}</specular>"
    if emis: s += f"<emissive>{f(list(emis) + [1])}</emissive>"
    s += f"<pbr><metal><metalness>{metal}</metalness><roughness>{rough}</roughness></metal></pbr></material>"
    return s

def sdf_geom(p):
    if p["kind"] == "box":
        return f"<geometry><box><size>{f(p['dims'])}</size></box></geometry>"
    r, l = p["dims"]
    return f"<geometry><cylinder><radius>{r:.5g}</radius><length>{l:.5g}</length></cylinder></geometry>"

def sdf_parts(parts, prefix, ind="      "):
    out = []
    for i, p in enumerate(parts):
        pose = f"<pose>{f(p['xyz'])} {f(p['rpy'])}</pose>"
        if p["vis"]:
            tr = f"<transparency>{1 - MAT[p['mat']][0][3]:.2f}</transparency>" if MAT[p['mat']][0][3] < 1 else ""
            out.append(f'{ind}<visual name="{prefix}_v{i}">{pose}{sdf_geom(p)}{sdf_material(p["mat"])}{tr}</visual>')
        if p["collide"]:
            surf = ""
            if p.get("belt"):   # TrackController belt: grippy along the belt (+x), as in the gz-sim conveyor example
                surf = "<surface><friction><ode><mu>0.7</mu><mu2>150</mu2><fdir1>0 1 0</fdir1></ode></friction></surface>"
            elif p["mu"] is not None:
                surf = (f"<surface><friction><ode><mu>{p['mu']}</mu><mu2>{p['mu']}</mu2></ode>"
                        f"<bullet><friction>{p['mu']}</friction><friction2>{p['mu']}</friction2></bullet></friction></surface>")
            out.append(f'{ind}<collision name="{prefix}_c{i}">{pose}{sdf_geom(p)}{surf}</collision>')
    return "\n".join(out)

def box_inertia(m, sx, sy, sz):
    return (f"<inertial><mass>{m}</mass><inertia><ixx>{m*(sy*sy+sz*sz)/12:.6g}</ixx><ixy>0</ixy><ixz>0</ixz>"
            f"<iyy>{m*(sx*sx+sz*sz)/12:.6g}</iyy><iyz>0</iyz><izz>{m*(sx*sx+sy*sy)/12:.6g}</izz></inertia></inertial>")

def link(name, pose, inertial, parts, ind="    ", rpy=(0, 0, 0)):
    return (f'{ind}<link name="{name}">\n{ind}  <pose>{f(pose)} {f(rpy)}</pose>\n{ind}  {inertial}\n'
            f'{sdf_parts(parts, name, ind + "  ")}\n{ind}</link>')

def with_raw(link_xml, raw):
    """Insert raw SDF (a textured visual, a sensor) just before a link's closing tag."""
    head, close, tail = link_xml.rpartition("</link>")
    indent = head[len(head.rstrip(" ")):]          # the closing tag's indentation
    return head.rstrip(" ").rstrip("\n") + raw + "\n" + indent + close + tail

def jpc(joint, topic, ind="    "):
    # use_velocity_commands: joint moves at its <limit><velocity>, effort-limited by <limit><effort>
    return (f'{ind}<plugin filename="gz-sim-joint-position-controller-system" name="gz::sim::systems::JointPositionController">\n'
            f'{ind}  <joint_name>{joint}</joint_name>\n{ind}  <topic>{topic}</topic>\n'
            f'{ind}  <p_gain>5</p_gain><i_gain>0</i_gain><d_gain>0</d_gain>\n'
            f'{ind}  <use_velocity_commands>true</use_velocity_commands>\n{ind}</plugin>')

# ---------------------------------------------------------------- key dimensions
DECK = 0.12               # deck top (station frame, z)
FLOOR = 0.22              # rail floor top == tray floor top when drone is landed
BAT = (0.09, 0.13, 0.035) # battery x, y, z
MAG_Y0, MAG_Y1 = -0.535, -0.375   # magazine inner y range (outside the prop disks, |y|<=0.32)
MAG_C = (MAG_Y0 + MAG_Y1) / 2      # -0.455
PUSH_L, PUSH_H, PUSH_W = 0.49, 0.0335, 0.088
PUSH_FRONT_RETRACTED = -0.537
PUSH_STROKE = 0.472       # front face to y=-0.065 -> new battery centred in tray
# landed drone: legs bottom at base_link z=-0.195 -> base_link at DECK+0.195
DRONE_Z = DECK + 0.195 + 0.001
TRAY_FLOOR_LOCAL = -0.096 # tray floor top in drone frame (DRONE_Z-0.096 = 0.220 = FLOOR)

# ---------------------------------------------------------------- station: base link
base = []
base += [box((0.9, 2.0, DECK), (0, -0.15, DECK / 2), mat="deck", collide=True, mu=0.9)]
base += [box((0.92, 2.02, 0.02), (0, -0.15, 0.01), mat="orange")]                       # base skirt
base += [box((0.56, 0.62, 0.002), (0, 0, DECK + 0.001), mat="pad")]                      # landing pad
# (the white "H" is gone: the precision-landing ArUco marker below replaces it)

# ---------------------------------------------------------------- precision-landing marker
# ArUco DICT_4X4_50 (same dictionary grid_server.py uses) id 10: ids 0-3 are already taken by
# grid_server's fence-corner podium markers. It replaces the old white "H". It can't be a big
# square at the exact pad centre: the feed rail (y < -0.09) and the catch belt (y > 0.05) both run
# over the centre line above the deck and would hide it. The free band between them is 0.14 m, so
# the marker is centred in that band, and the drone's landing camera sits at the same (x, y) offset.
ARUCO_ID = 10
ARUCO_BLACK = 0.10                    # black square edge, m (4x4 data + 1-cell border = 6 cells)
ARUCO_TILE = ARUCO_BLACK * 8 / 6      # + 1-cell white quiet zone on every side
ARUCO_XY = (0.0, -0.02)               # station frame; y band -0.087..0.047 clears rail and belt
ARUCO_PNG = f"aruco_4x4_50_id{ARUCO_ID}.png"
LANDING_CAM_XYZ = (ARUCO_XY[0], ARUCO_XY[1], -0.107)   # drone frame: under the tray floor (-0.100)

def write_aruco_png(path, marker_id, px_per_cell=50):
    import cv2
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    img = cv2.aruco.generateImageMarker(d, marker_id, 6 * px_per_cell)
    img = cv2.copyMakeBorder(img, px_per_cell, px_per_cell, px_per_cell, px_per_cell,
                             cv2.BORDER_CONSTANT, value=255)
    os.makedirs(os.path.dirname(path), exist_ok=True)
    cv2.imwrite(path, img)

ARUCO_VISUAL = (
    f'\n      <!-- precision-landing marker: ArUco DICT_4X4_50 id {ARUCO_ID}, {ARUCO_BLACK * 100:.0f} cm black square -->'
    f'\n      <visual name="aruco_marker"><pose>{ARUCO_XY[0]} {ARUCO_XY[1]} {DECK + 0.004} 0 0 0</pose>'
    f'<geometry><box><size>{ARUCO_TILE:.5g} {ARUCO_TILE:.5g} 0.001</size></box></geometry>'
    f'<material><ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse><specular>0.05 0.05 0.05 1</specular>'
    f'<pbr><metal><albedo_map>model://battery_swap_station/materials/textures/{ARUCO_PNG}</albedo_map>'
    f'<metalness>0</metalness><roughness>1</roughness></metal></pbr></material></visual>')
for sx in (-1, 1):                                                                        # glowing corner marks
    for sy in (-1, 1):
        base += [box((0.08, 0.012, 0.002), (sx * 0.24, sy * 0.30, DECK + 0.0025), mat="cyan_led"),
                 box((0.012, 0.08, 0.002), (sx * 0.274, sy * 0.266, DECK + 0.0025), mat="cyan_led")]
# feed rail (push-slide track)
RB0, RB1 = -1.03, -0.09
base += [box((0.12, RB1 - RB0, FLOOR - DECK - 0.006), (0, (RB0 + RB1) / 2, (DECK + FLOOR - 0.006) / 2), mat="frame"),
         box((0.12, RB1 - RB0, 0.006), (0, (RB0 + RB1) / 2, FLOOR - 0.003), mat="alu"),
         col((0.12, RB1 - RB0, FLOOR - DECK), (0, (RB0 + RB1) / 2, (DECK + FLOOR) / 2), mu=0.3)]
for y0, y1 in ((-0.37, -0.09), (-1.02, -0.541)):
    for sx in (-1, 1):
        base += [box((0.006, y1 - y0, 0.02), (sx * 0.051, (y0 + y1) / 2, FLOOR + 0.01), mat="alu", collide=True, mu=0.2)]
# magazine (gravity stack, holds 4; refilled from the top by the lift belt)
MT = 0.46
base += [box((0.006, MAG_Y1 - MAG_Y0 + 0.008, MT - FLOOR), (sx * 0.051, MAG_C, (FLOOR + MT) / 2), mat="acrylic", collide=True, mu=0.2) for sx in (-1, 1)]
base += [box((0.108, 0.004, 0.50 - (FLOOR + 0.04)), (0, MAG_Y1 + 0.002, (FLOOR + 0.04 + 0.50) / 2), mat="alu", collide=True, mu=0.2)]   # front wall = stop for packs dropped from the lift
base += [box((0.108, 0.004, 0.395 - (FLOOR + 0.0365)), (0, MAG_Y0 - 0.002, (FLOOR + 0.0365 + 0.395) / 2), mat="alu", collide=True, mu=0.2)]
base += [box((0.01, 0.01, 0.50 - FLOOR), (sx * 0.059, MAG_Y1 + 0.004, (FLOOR + 0.50) / 2), mat="orange") for sx in (-1, 1)]
base += [box((0.01, 0.01, 0.395 - FLOOR), (sx * 0.059, MAG_Y0 - 0.004, (FLOOR + 0.395) / 2), mat="orange") for sx in (-1, 1)]
base += [box((0.01, MAG_Y1 - MAG_Y0 + 0.018, 0.006), (sx * 0.059, MAG_C, MT + 0.003), mat="orange") for sx in (-1, 1)]
base += [box((0.06, 0.002, 0.006), (0, MAG_Y1 + 0.0045, 0.47), mat="cyan_led")]
# push-slide actuator housing
base += [box((0.14, 0.10, 0.105), (0, -1.08, DECK + 0.0525), mat="frame", collide=True),   # top 0.225, lift belt passes over it
         box((0.142, 0.02, 0.107), (0, -1.04, DECK + 0.0525), mat="orange"),
         box((0.03, 0.002, 0.01), (0, -1.0295, DECK + 0.08), mat="green_led")]
# clamp tracks (visual)
base += [box((0.20, 0.03, 0.003), (sx * 0.235, sy * 0.2, DECK + 0.0015), mat="alu") for sx in (-1, 1) for sy in (-1, 1)]
# charging tunnel over the return belt (x 0.73..0.87, top 0.11)
CH_Y0, CH_Y1, CH_X = -1.0, -0.40, 0.80
for sx in (-1, 1):
    xw = CH_X + sx * 0.09
    base += [box((0.02, CH_Y1 - CH_Y0, 0.25), (xw, (CH_Y0 + CH_Y1) / 2, 0.125), mat="frame", collide=True),
             box((0.002, CH_Y1 - CH_Y0 - 0.06, 0.012), (xw + sx * 0.011, (CH_Y0 + CH_Y1) / 2, 0.20), mat="green_led"),
             box((0.002, CH_Y1 - CH_Y0 - 0.1, 0.006), (xw - sx * 0.011, (CH_Y0 + CH_Y1) / 2, 0.128), mat="copper")]
base += [box((0.20, CH_Y1 - CH_Y0, 0.02), (CH_X, (CH_Y0 + CH_Y1) / 2, 0.26), mat="orange"),
         box((0.06, 0.04, 0.04), (CH_X, -0.97, 0.29), mat="frame")]          # stop-pin servo housing

# ---------------------------------------------------------------- conveyor loop (separate static model)
# belts: name -> (top-surface start xyz, end xyz, width). The belt surface moves from start to end.
BELTS = {
    "catch":    ((0.0, 0.05, 0.16),   (0.0, 0.61, 0.16),   0.13),   # under the tray exit, +y
    "transfer": ((-0.08, 0.705, 0.135), (0.72, 0.705, 0.135), 0.17), # +x
    "return":   ((0.80, 0.80, 0.11),  (0.80, -1.75, 0.11), 0.20),   # -y, through the charger (wide: packs land off-centre)
    "cross":    ((0.88, -1.84, 0.085), (0.075, -1.84, 0.085), 0.16), # -x, behind the station
    "lift":     ((0.0, -2.00, 0.0),   (0.0, -0.545, 0.42), 0.12),   # +y incline up to the magazine top
}
BELT_T = 0.02

def belt_frame(s, e):
    s, e = np.array(s, float), np.array(e, float)
    d = e - s
    L = float(np.linalg.norm(d))
    yaw = math.atan2(d[1], d[0])
    pitch = -math.atan2(d[2], math.hypot(d[0], d[1]))
    R = euler_matrix(0, pitch, yaw, "sxyz")
    nrm = R[:3, 2]
    c = (s + e) / 2 - nrm * BELT_T / 2
    R[:3, 3] = c
    return L, (0.0, pitch, yaw), R

def belt_parts(L, W):
    return [P("box", (L, W, BELT_T), mat="belt", collide=True, vis=True) | {"belt": True},
            box((L - 0.02, 0.01, 0.0005), (0, 0, BELT_T / 2 + 0.0003), mat="cyan_led"),
            cyl(BELT_T / 2 + 0.003, W + 0.006, (L / 2, 0, 0), (math.pi / 2, 0, 0), mat="alu"),
            cyl(BELT_T / 2 + 0.003, W + 0.006, (-L / 2, 0, 0), (math.pi / 2, 0, 0), mat="alu"),
            box((L, 0.006, BELT_T + 0.012), (0, W / 2 + 0.004, -0.004), mat="frame"),
            box((L, 0.006, BELT_T + 0.012), (0, -W / 2 - 0.004, -0.004), mat="frame")]

BELT_LINKS = {}
frame = []      # static guards, stop walls and legs (world coords)
for nm, (s, e, W) in BELTS.items():
    L, rpy, T = belt_frame(s, e)
    BELT_LINKS[nm] = (tuple(T[:3, 3]), rpy, belt_parts(L, W), T)
    # legs every ~0.45 m
    nlegs = max(2, int(L / 0.45) + 1)
    for k in range(nlegs):
        u = (k + 0.5) / nlegs
        p = np.array(s) + u * (np.array(e) - np.array(s))
        zb = p[2] - BELT_T - 0.006
        if zb > 0.02:
            frame.append(box((0.03, 0.03, zb), (p[0], p[1], zb / 2), mat="frame"))

def wall(x0, y0, x1, y1, z0, z1, mat="alu"):
    return box((max(abs(x1 - x0), 0.006), max(abs(y1 - y0), 0.006), z1 - z0),
               ((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2), mat=mat, collide=True, mu=0.2)
# catch belt side guards (stay below the tray bottom at z 0.215)
frame += [wall(sx * 0.072, 0.08, sx * 0.072, 0.60, 0.14, 0.20) for sx in (-1, 1)]
# transfer: stop wall, start wall, near-side guard (open where the catch belt feeds in)
frame += [wall(-0.09, 0.80, 0.73, 0.80, 0.115, 0.20, "orange"), wall(-0.087, 0.62, -0.087, 0.80, 0.115, 0.20),
          wall(0.07, 0.614, 0.72, 0.614, 0.115, 0.165)]
def slant(x0, y0, x1, y1, z0, z1, mat="alu"):
    """Thin guard wall along an arbitrary line in the xy plane (for funnels)."""
    L = math.hypot(x1 - x0, y1 - y0)
    return box((L, 0.006, z1 - z0), ((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2),
               (0, 0, math.atan2(y1 - y0, x1 - x0)), mat=mat, collide=True, mu=0.2)
# return: stop + back wall at the transfer drop, side guards.
# Packs fall off the transfer belt (ends x=0.72) with almost no forward speed, so they land
# against the near side, ~x 0.72..0.82, often yawed a few degrees. With the old 0.14 m belt the
# near guard started at x=0.724 -- inside that footprint -- and the pack's corner jammed on the
# guard's end as the belt pulled it -y. Now: 0.20 m belt and guards at x 0.697 / 0.903 where the
# packs land, then a gentle (~3 deg) funnel down to the charger tunnel's opening (x 0.72..0.88),
# and guards flush with the tunnel walls after it so nothing steps in on the way to the cross belt.
RG_N, RG_F = 0.697, 0.903        # wide guards at the landing zone (inner faces 0.700 / 0.900)
TN_N, TN_F = 0.717, 0.883        # tunnel-width guards (inner faces 0.720 / 0.880 = tunnel walls)
frame += [wall(0.906, 0.60, 0.906, 0.81, 0.09, 0.19, "orange"), wall(0.69, 0.813, 0.91, 0.813, 0.09, 0.19),
          wall(RG_N, -0.05, RG_N, 0.60, 0.09, 0.14), wall(RG_F, -0.05, RG_F, 0.60, 0.09, 0.14),
          slant(RG_N, -0.05, TN_N, CH_Y1, 0.09, 0.14), slant(RG_F, -0.05, TN_F, CH_Y1, 0.09, 0.14),
          wall(TN_N, -1.74, TN_N, CH_Y0, 0.09, 0.14), wall(TN_F, -1.74, TN_F, CH_Y0, 0.09, 0.14)]
# cross: stop wall, end wall, near guard
frame += [wall(0.06, -1.928, 0.90, -1.928, 0.065, 0.15, "orange"), wall(0.893, -1.93, 0.893, -1.75, 0.065, 0.15),
          wall(0.075, -1.753, 0.72, -1.753, 0.065, 0.115)]
# lift: tilted side guards in the lift frame (local +y = world -x)
Llift, rpy_lift, T_lift = BELT_LINKS["lift"][0], BELT_LINKS["lift"][1], BELT_LINKS["lift"][3]
def lift_guard(local_x0, local_x1, local_y, mat):
    xm = (local_x0 + local_x1) / 2
    pw = T_lift @ np.array([xm, local_y, 0.015, 1.0])
    return P("box", (local_x1 - local_x0, 0.006, 0.05), tuple(pw[:3]), rpy_lift, mat=mat, collide=True, mu=0.2)
L_lift = float(np.linalg.norm(np.subtract(BELTS["lift"][1], BELTS["lift"][0])))
frame += [lift_guard(-L_lift / 2, L_lift / 2, 0.069, "orange"),                       # world -x side = stop for packs from the cross belt
          lift_guard(-L_lift / 2 + 0.29, L_lift / 2, -0.069, "alu")]                  # world +x side, open where packs enter
LIFT_DEG = math.degrees(-rpy_lift[1])

# ---------------------------------------------------------------- station: moving links
PUSH_POSE = (0, PUSH_FRONT_RETRACTED - PUSH_L / 2, FLOOR + 0.0005 + PUSH_H / 2)
pusher = [box((PUSH_W, PUSH_L, PUSH_H), mat="alu", collide=True, mu=0.4),
          box((PUSH_W + 0.001, 0.006, PUSH_H + 0.001), (0, PUSH_L / 2 - 0.003, 0), mat="orange"),
          box((0.03, PUSH_L - 0.02, 0.001), (0, 0, PUSH_H / 2 + 0.0003), mat="carbon"),
          cyl(0.008, 0.08, (0, -PUSH_L / 2 - 0.04, 0), (math.pi / 2, 0, 0), mat="alu")]

CLAMP_Z = DECK + 0.004 + 0.02
def clamp(side):  # side=-1 left (-x), +1 right (+x); pad faces the drone
    s = -side
    return [box((0.02, 0.52, 0.04), mat="orange", collide=True, mu=0.6),
            box((0.004, 0.50, 0.03), (s * 0.012, 0, 0), mat="rubber", collide=True, mu=1.0),
            box((0.04, 0.06, 0.03), (-s * 0.03, 0.2, -0.005), mat="frame"),
            box((0.04, 0.06, 0.03), (-s * 0.03, -0.2, -0.005), mat="frame"),
            box((0.001, 0.4, 0.006), (s * 0.0105, 0, 0.012), mat="cyan_led")]
CL_POSE = {-1: (-0.324, 0, CLAMP_Z), 1: (0.324, 0, CLAMP_Z)}
CL_CLOSE = {-1: 0.181, 1: 0.184}   # pad touches rear legs (x=-0.145) / front legs (x=+0.128) + ~2 mm squeeze

# charger stop pin: 0 = down (holds packs in the charger), 0.06 = up (releases)
PIN_POSE = (CH_X, -0.97, 0.11 + 0.005 + 0.025)
pin = [box((0.13, 0.01, 0.05), mat="orange", collide=True, mu=0.2),
       box((0.13, 0.002, 0.008), (0, 0.006, 0.018), mat="red_led"),
       cyl(0.006, 0.12, (0, 0, 0.085), mat="alu")]

# ---------------------------------------------------------------- drone tray + gates (drone frame)
tray = [box((0.112, 0.15, 0.004), (0, 0, -0.054), mat="carbon", collide=True, mu=0.3),
        box((0.112, 0.14, 0.004), (0, 0, -0.098), mat="carbon", collide=True, mu=0.3),
        box((0.004, 0.14, 0.04), (-0.050, 0, -0.076), mat="carbon", collide=True, mu=0.3),
        box((0.004, 0.14, 0.04), (0.050, 0, -0.076), mat="carbon", collide=True, mu=0.3),
        box((0.114, 0.006, 0.006), (0, 0.067, -0.1005), mat="orange"),
        box((0.114, 0.006, 0.006), (0, -0.067, -0.1005), mat="orange"),
        box((0.001, 0.10, 0.004), (-0.0525, 0, -0.07), mat="cyan_led"),
        box((0.001, 0.10, 0.004), (0.0525, 0, -0.07), mat="cyan_led")]
tray += [cyl(0.005, 0.006, (sx * 0.045, sy * 0.06, -0.049), mat="alu") for sx in (-1, 1) for sy in (-1, 1)]
GATE_POSE = {"gate_in": (0, -0.0715, -0.0565), "gate_out": (0, 0.0715, -0.0565)}
# 3 cm tall x 8 cm wide: the swing keeps the bottom edge >= 9.5 mm above the feed rail top and
# the gate fits between the rail guides (|x| >= 0.048), so the entry gate can open whatever the
# drone's y offset. Still covers the top 25 mm of the 35 mm pack; the lid stops it lifting > 6.5 mm.
gate = [box((0.08, 0.003, 0.030), (0, 0, -0.016), mat="orange", collide=True, mu=0.3),
        cyl(0.0025, 0.084, (0, 0, 0), (0, math.pi / 2, 0), mat="alu")]

# landing camera housing (drone frame, relative to LANDING_CAM_XYZ); lens faces down
lcam = [box((0.026, 0.026, 0.012), mat="carbon"),
        cyl(0.007, 0.004, (0, 0, -0.008), mat="rubber"),
        box((0.016, 0.002, 0.002), (0, 0.012, 0.004), mat="cyan_led")]

# ---------------------------------------------------------------- battery
battery = [box(BAT, mat="battery", collide=True, mu=0.8),
           box((0.0905, 0.05, 0.0355), mat="green"),
           box((0.0905, 0.008, 0.0355), (0, 0.061, 0), mat="carbon"),
           box((0.0905, 0.008, 0.0355), (0, -0.061, 0), mat="carbon"),
           box((0.008, 0.008, 0.001), (0.03, 0.04, BAT[2] / 2 + 0.0003), mat="green_led")]
battery += [box((0.015, 0.002, 0.008), (sx * 0.022, sy * 0.0655, 0), mat="copper") for sx in (-1, 1) for sy in (-1, 1)]

# ================================================================= write SDF
def write(path, text):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    open(path, "w").write(text)

def model_config(name, desc, deps=()):
    d = "".join(f"\n    <model><uri>model://{x}</uri></model>" for x in deps)
    dep = f"\n  <depend>{d}\n  </depend>" if deps else ""
    return f"""<?xml version="1.0"?>
<model>
  <name>{name}</name>
  <version>1.0</version>
  <sdf version="1.9">model.sdf</sdf>
  <author><name>Shivraj</name></author>
  <description>{desc}</description>{dep}
</model>
"""

M = os.path.join(OUT, "models")

# --- station
st = ['<?xml version="1.0"?>', '<sdf version="1.9">', '  <model name="battery_swap_station">',
      '    <!-- Frame: origin = centre of the landing pad on the ground. Drone lands at (0, 0) facing +x.',
      '         Battery path: magazine (-y) -> drone tray -> drops onto the catch belt (+y) -> conveyor loop -> magazine top. -->',
      with_raw(link("base", (0, 0, 0), box_inertia(50, 0.9, 2.0, 0.12).replace("<inertial>", f"<inertial><pose>0 -0.15 0.06 0 0 0</pose>"), base), ARUCO_VISUAL),
      '    <joint name="base_to_world" type="fixed"><parent>world</parent><child>base</child></joint>',
      '',
      '    <!-- PUSH SLIDE: pushes the bottom magazine battery into the drone tray (0 = retracted) -->',
      link("pusher", PUSH_POSE, box_inertia(0.4, PUSH_W, PUSH_L, PUSH_H), pusher),
      f'''    <joint name="pusher_joint" type="prismatic">
      <parent>base</parent><child>pusher</child>
      <axis><xyz>0 1 0</xyz><limit><lower>-0.005</lower><upper>0.48</upper><effort>80</effort><velocity>0.12</velocity></limit>
        <dynamics><damping>2</damping></dynamics></axis>
    </joint>''', '',
      '    <!-- CENTERING CLAMPS: squeeze the landing legs so the tray lines up with the rail (0 = open) -->',
      link("clamp_left", CL_POSE[-1], box_inertia(0.3, 0.02, 0.52, 0.04), clamp(-1)),
      link("clamp_right", CL_POSE[1], box_inertia(0.3, 0.02, 0.52, 0.04), clamp(1))]
st += ['', '    <!-- CHARGER STOP PIN: holds returning packs in the charging tunnel (0 = down/hold, 0.06 = up/release) -->',
       link("charger_pin", PIN_POSE, box_inertia(0.05, 0.13, 0.01, 0.05), pin),
       '''    <joint name="charger_pin_joint" type="prismatic">
      <parent>base</parent><child>charger_pin</child>
      <axis><xyz>0 0 1</xyz><limit><lower>-0.005</lower><upper>0.06</upper><effort>20</effort><velocity>0.15</velocity></limit>
        <dynamics><damping>1</damping></dynamics></axis>
    </joint>''']
for nm, ax in (("clamp_left", "1 0 0"), ("clamp_right", "-1 0 0")):
    st.append(f'''    <joint name="{nm}_joint" type="prismatic">
      <parent>base</parent><child>{nm}</child>
      <axis><xyz>{ax}</xyz><limit><lower>-0.005</lower><upper>0.19</upper><effort>15</effort><velocity>0.08</velocity></limit>
        <dynamics><damping>2</damping></dynamics></axis>
    </joint>''')
st += ['', '    <!-- servo controllers (send gz.msgs.Double on the topics) -->',
       jpc("pusher_joint", "/swap_station/pusher_cmd"),
       jpc("clamp_left_joint", "/swap_station/clamp_left_cmd"),
       jpc("clamp_right_joint", "/swap_station/clamp_right_cmd"),
       jpc("charger_pin_joint", "/swap_station/charger_pin_cmd"),
       '    <plugin filename="gz-sim-joint-state-publisher-system" name="gz::sim::systems::JointStatePublisher"/>',
       '  </model>', '</sdf>', '']
write(f"{M}/battery_swap_station/model.sdf", "\n".join(st))
write_aruco_png(f"{M}/battery_swap_station/materials/textures/{ARUCO_PNG}", ARUCO_ID)
write(f"{M}/battery_swap_station/model.config",
      model_config("battery_swap_station", "Automatic battery swap station: gravity-stack magazine, push slide, centering clamps, charging tunnel with stop pin."))

# --- conveyor loop (static; each belt driven by its own TrackController)
cv = ['<?xml version="1.0"?>', '<sdf version="1.9">', '  <model name="station_conveyors">', '    <static>true</static>',
      '    <!-- Spent-pack return loop: catch -> transfer -> return (through charger) -> cross -> lift -> magazine top.',
      '         Belt speed (m/s) on /conveyor/<name>/cmd_vel as gz.msgs.Double. Positive = normal direction. -->',
      link("frame", (0, 0, 0), box_inertia(20, 1, 1, 0.1), frame)]
for nm, (xyz, rpy, parts, _) in BELT_LINKS.items():
    cv.append(link(f"belt_{nm}", xyz, box_inertia(2, 0.5, 0.15, 0.02), parts, rpy=rpy))
for nm in BELT_LINKS:
    cv.append(f'''    <plugin filename="gz-sim-track-controller-system" name="gz::sim::systems::TrackController">
      <link>belt_{nm}</link>
      <velocity_topic>/conveyor/{nm}/cmd_vel</velocity_topic>
      <odometry_publish_frequency>1</odometry_publish_frequency>
      <min_velocity>-0.3</min_velocity>
      <max_velocity>0.3</max_velocity>
    </plugin>''')
cv += ['  </model>', '</sdf>', '']
write(f"{M}/station_conveyors/model.sdf", "\n".join(cv))
write(f"{M}/station_conveyors/model.config", model_config("station_conveyors", "Five-belt return loop for spent packs: catch, transfer, return (through charger), cross and lift into the magazine."))

# --- battery
bt = ['<?xml version="1.0"?>', '<sdf version="1.9">', '  <model name="swap_battery">',
      link("battery_link", (0, 0, 0), box_inertia(0.25, *BAT), battery), '  </model>', '</sdf>', '']
write(f"{M}/swap_battery/model.sdf", "\n".join(bt))
write(f"{M}/swap_battery/model.config", model_config("swap_battery", "Dummy 0.25 kg battery block (90 x 130 x 35 mm) for the payload tray."))

# --- drone: user's SDF + tray + gates
drone = open(USER_DRONE_SDF).read()
tray_block = "\n".join([
    "    <!-- ============ PAYLOAD TRAY (battery slot) ============",
    "         Open-ended slot under the body; the battery slides in/out along y.",
    "         Two servo gates (gate_in at -y, gate_out at +y) lock it in flight.",
    "         Gate command: 0 = closed, 1.6 rad = open (swung up, outwards). -->",
    link("payload_tray", (0, 0, 0), box_inertia(0.08, 0.112, 0.15, 0.05).replace("<inertial>", "<inertial><pose>0 0 -0.076 0 0 0</pose>"), tray),
    '    <joint name="payload_tray_joint" type="fixed">\n      <parent>iris_with_standoffs::base_link</parent>\n      <child>payload_tray</child>\n    </joint>',
    link("gate_in", GATE_POSE["gate_in"], box_inertia(0.01, 0.08, 0.003, 0.030).replace("<inertial>", "<inertial><pose>0 0 -0.016 0 0 0</pose>"), gate),
    link("gate_out", GATE_POSE["gate_out"], box_inertia(0.01, 0.08, 0.003, 0.030).replace("<inertial>", "<inertial><pose>0 0 -0.016 0 0 0</pose>"), gate),
] + [f'''    <joint name="{g}_joint" type="revolute">
      <parent>payload_tray</parent><child>{g}</child>
      <!-- lower limit a little below the closed (0) position: a velocity-driven joint that starts
           a hair past its limit (gate_in rests at -6e-17 rad) gets locked there by DART and never opens -->
      <axis><xyz>{ax}</xyz><limit><lower>-0.05</lower><upper>1.62</upper><effort>2</effort><velocity>2.5</velocity></limit>
        <dynamics><damping>0.002</damping></dynamics></axis>
    </joint>''' for g, ax in (("gate_in", "-1 0 0"), ("gate_out", "1 0 0"))] + [
    "    <!-- ============ PRECISION-LANDING CAMERA ============",
    "         Looks straight down from under the tray floor, at the same (x, y) offset as the",
    f"         pad's ArUco marker ({LANDING_CAM_XYZ[0]}, {LANDING_CAM_XYZ[1]}), so it is directly above it when landed centred.",
    "         ~8 cm above the marker after touchdown: wide FOV and a 2 cm near clip.",
    "         Visual only (no collision), so it can't catch on the feed rail or the batteries. -->",
    with_raw(link("landing_cam_link", LANDING_CAM_XYZ, box_inertia(0.015, 0.026, 0.026, 0.012), lcam), """
      <sensor name="landing_cam" type="camera">
        <pose>0 0 -0.008 0 1.5708 0</pose>
        <topic>landing_cam/image</topic>
        <gz_frame_id>landing_cam_link</gz_frame_id>
        <always_on>1</always_on>
        <update_rate>15</update_rate>
        <visualize>1</visualize>
        <camera>
          <horizontal_fov>1.6</horizontal_fov>
          <image><width>640</width><height>480</height><format>R8G8B8</format></image>
          <clip><near>0.02</near><far>50</far></clip>
        </camera>
      </sensor>"""),
    '    <joint name="landing_cam_joint" type="fixed">\n      <parent>payload_tray</parent>\n      <child>landing_cam_link</child>\n    </joint>',
]) + "\n\n"
assert "    <!-- plugins -->" in drone
drone = drone.replace("    <!-- plugins -->", tray_block + "    <!-- plugins -->", 1)

ctrl = "\n".join(["", "    <!-- payload gate servos: both gates share one command topic -->",
                  jpc("gate_in_joint", "/drone/payload/gate_cmd"),
                  jpc("gate_out_joint", "/drone/payload/gate_cmd"),
                  """    <!-- OPTIONAL: drive the gates from ArduPilot instead (SERVO12, DO_SET_SERVO 12 1100/1900).
         Paste this <control> inside the ArduPilotPlugin block. Do not also publish to the topic by hand.
      <control channel="11">
        <jointName>gate_out_joint</jointName>
        <multiplier>1.6</multiplier>
        <offset>-0.375</offset>
        <servo_min>1100</servo_min>
        <servo_max>1900</servo_max>
        <type>COMMAND</type>
        <cmd_topic>/drone/payload/gate_cmd</cmd_topic>
        <p_gain>2</p_gain>
      </control>
    -->""", ""])
drone = drone.replace("\n  </model>\n</sdf>", ctrl + "\n  </model>\n</sdf>", 1)
assert "gate_out_joint" in drone
write(f"{M}/iris_with_gimbal/model.sdf", drone)
write(f"{M}/iris_with_gimbal/model.config", model_config(
    "iris_with_gimbal", "Iris + gimbal + depth camera + lidar + payload battery tray with two servo gates.",
    ("iris_with_standoffs", "gimbal_small_3d")))

# --- world
plugins = open(os.path.join(IRIS_MODELS, "..", "worlds", "iris_runway.sdf")).read()
plug_start = plugins.index("    <physics")
plug_end = plugins.index("    <light")
world = f'''<?xml version="1.0" ?>
<sdf version="1.9">
  <world name="battery_swap">
{plugins[plug_start:plug_end]}    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.85 0.85 0.85 1</diffuse>
      <specular>0.4 0.4 0.4 1</specular>
      <direction>-0.4 0.3 -0.9</direction>
    </light>

    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision"><geometry><plane><normal>0 0 1</normal><size>100 100</size></plane></geometry></collision>
        <visual name="visual"><geometry><plane><normal>0 0 1</normal><size>100 100</size></plane></geometry>
          <material><ambient>0.35 0.37 0.35 1</ambient><diffuse>0.45 0.48 0.45 1</diffuse></material></visual>
      </link>
    </model>

    <include>
      <uri>model://battery_swap_station</uri>
      <name>swap_station</name>
      <pose>0 0 0 0 0 0</pose>
    </include>

    <include>
      <uri>model://station_conveyors</uri>
      <name>station_conveyors</name>
      <pose>0 0 0 0 0 0</pose>
    </include>

    <!-- drone parked on the swap pad (legs on the deck at z={DECK}) -->
    <include>
      <uri>model://iris_with_gimbal</uri>
      <name>iris</name>
      <pose>0 0 {DRONE_Z:.4f} 0 0 0</pose>
    </include>

    <!-- battery_0 starts inside the drone tray, battery_1..4 are stacked in the magazine -->
'''
bz0 = DRONE_Z + TRAY_FLOOR_LOCAL + BAT[2] / 2 + 0.0005
world += f'''    <include><uri>model://swap_battery</uri><name>battery_0</name><pose>0 0 {bz0:.4f} 0 0 0</pose></include>\n'''
for i in range(4):
    z = FLOOR + BAT[2] / 2 + 0.0005 + i * (BAT[2] + 0.0005)
    world += f'''    <include><uri>model://swap_battery</uri><name>battery_{i+1}</name><pose>0 {MAG_C:.3f} {z:.4f} 0 0 0</pose></include>\n'''
world += "  </world>\n</sdf>\n"
write(f"{OUT}/worlds/battery_swap.sdf", world)

# ================================================================= GLB
def mk_mat(m):
    rgba, metal, rough, emis = MAT[m]
    kw = dict(baseColorFactor=[int(255 * c) for c in rgba], metallicFactor=metal, roughnessFactor=rough, name=m)
    if emis: kw["emissiveFactor"] = list(emis)
    if rgba[3] < 1: kw["alphaMode"] = "BLEND"
    return PBRMaterial(**kw)
MATS = {k: mk_mat(k) for k in MAT}

def part_mesh(p, T=np.eye(4)):
    if p["kind"] == "box":
        m = trimesh.creation.box(extents=p["dims"])
    else:
        m = trimesh.creation.cylinder(radius=p["dims"][0], height=p["dims"][1], sections=40)
    M_ = euler_matrix(*p["rpy"], "sxyz"); M_[:3, 3] = p["xyz"]
    m.apply_transform(T @ M_)
    m.visual = trimesh.visual.TextureVisuals(material=MATS[p["mat"]])
    return m

def tf(xyz):
    T = np.eye(4); T[:3, 3] = xyz; return T

def add_parts(scene, parts, T, tag):
    # merge same-material parts per link to keep the GLB light
    groups = {}
    for p in parts:
        if p["vis"]:
            groups.setdefault(p["mat"], []).append(part_mesh(p, T))
    for mname, ms in groups.items():
        m = trimesh.util.concatenate(ms) if len(ms) > 1 else ms[0]
        m.visual = trimesh.visual.TextureVisuals(material=MATS[mname])
        scene.add_geometry(m, node_name=f"{tag}_{mname}", geom_name=f"{tag}_{mname}")

Z_UP_TO_Y_UP = np.array([[1, 0, 0, 0], [0, 0, 1, 0], [0, -1, 0, 0], [0, 0, 0, 1]], float)

def export(scene, path):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    scene.apply_transform(Z_UP_TO_Y_UP)   # glTF convention is Y-up
    scene.export(path)

G = os.path.join(OUT, "glb")
def station_scene(pusher_q=0.0, clamp_q=(0, 0)):
    s = trimesh.Scene()
    add_parts(s, base, np.eye(4), "base")
    add_parts(s, pusher, tf(np.add(PUSH_POSE, (0, pusher_q, 0))), "pusher")
    add_parts(s, clamp(-1), tf(np.add(CL_POSE[-1], (clamp_q[0], 0, 0))), "clamp_left")
    add_parts(s, clamp(1), tf(np.add(CL_POSE[1], (-clamp_q[1], 0, 0))), "clamp_right")
    add_parts(s, pin, tf(PIN_POSE), "charger_pin")
    add_parts(s, frame, np.eye(4), "conv_frame")
    for nm, (_, _, parts, T) in BELT_LINKS.items():
        add_parts(s, parts, T, f"belt_{nm}")
    return s

def gate_T(name, q):
    s = -1 if name == "gate_in" else 1
    R = euler_matrix(s * q, 0, 0, "sxyz"); R[:3, 3] = GATE_POSE[name]; return R

def tray_scene(T=np.eye(4), gate_q=0.0, s=None):
    s = s or trimesh.Scene()
    add_parts(s, tray, T, "tray")
    for g in GATE_POSE: add_parts(s, gate, T @ gate_T(g, gate_q), g)
    return s

s = station_scene(); export(s, f"{G}/battery_swap_station.glb")
s = trimesh.Scene(); add_parts(s, battery, np.eye(4), "battery"); export(s, f"{G}/swap_battery.glb")
s = tray_scene(); add_parts(s, battery, tf((0, 0, TRAY_FLOOR_LOCAL + BAT[2] / 2 + 0.0005)), "battery"); export(s, f"{G}/payload_tray_with_battery.glb")

# assembly: station + iris (upstream meshes) + tray + batteries, mid-swap pose
def iris_into(scene, T):
    body = trimesh.load(os.path.join(IRIS_MODELS, "iris_with_standoffs/meshes/iris.dae"), force="mesh")
    body.merge_vertices()
    body = body.simplify_quadric_decimation(face_count=60000)
    body.apply_transform(T)
    body.visual = trimesh.visual.TextureVisuals(material=PBRMaterial(baseColorFactor=[235, 235, 240, 255], metallicFactor=0.2, roughnessFactor=0.4, name="iris_body"))
    scene.add_geometry(body, node_name="iris_body")
    for i, (xyz, mesh) in enumerate((((0.13, -0.22, 0.023), "ccw"), ((-0.13, 0.2, 0.023), "ccw"),
                                     ((0.13, 0.22, 0.023), "cw"), ((-0.13, -0.2, 0.023), "cw"))):
        pr = trimesh.load(os.path.join(IRIS_MODELS, f"iris_with_standoffs/meshes/iris_prop_{mesh}.dae"), force="mesh")
        pr.apply_transform(T @ tf(xyz))
        pr.visual = trimesh.visual.TextureVisuals(material=PBRMaterial(baseColorFactor=[20, 20, 25, 255], roughnessFactor=0.5, name="prop"))
        scene.add_geometry(pr, node_name=f"prop_{i}")
    for (x, y) in ((0.123, 0.22), (0.123, -0.22), (-0.14, 0.21), (-0.14, -0.21)):   # landing legs
        add_parts(scene, [cyl(0.005, 0.17, (x, y, -0.11), mat="carbon")], T, f"leg_{x}_{y}")

def assembly(pusher_q, gate_q, clamp_q, path):
    s = station_scene(pusher_q, clamp_q)
    Td = tf((0, 0, DRONE_Z))
    iris_into(s, Td)
    tray_scene(Td, gate_q, s)
    # batteries: in-tray (old one being pushed out), the one on the pusher path, and the stack
    by = min(pusher_q, PUSH_STROKE) - PUSH_STROKE    # new battery travels with the pusher front
    zf = FLOOR + BAT[2] / 2 + 0.0005
    add_parts(s, battery, tf((0, MAG_C + pusher_q, zf)), "battery_new")
    old_y = max(0.0, MAG_C + pusher_q + BAT[1])       # old battery pushed ahead of the new one
    add_parts(s, battery, tf((0, old_y, zf)), "battery_old")
    for i in range(3):
        z0 = FLOOR + PUSH_H + 0.0005 if pusher_q > 0.13 else FLOOR + BAT[2] + 0.0005
        z = z0 + BAT[2] / 2 + 0.0005 + i * (BAT[2] + 0.0005)
        add_parts(s, battery, tf((0, MAG_C, z)), f"battery_stack_{i}")
    export(s, path)
    return s

assembly(0.0, 0.0, (0, 0), f"{G}/assembly_landed.glb")
assembly(0.22, 1.6, [CL_CLOSE[-1], CL_CLOSE[1]], f"{G}/assembly_mid_swap.glb")
print("ok, lift angle", round(LIFT_DEG, 2))
