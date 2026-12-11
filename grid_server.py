from flask import Flask, Response, render_template_string, request
from pymavlink import mavutil
import argparse, math, json, threading, time, subprocess, tempfile, os, random

def parse_args():
    p = argparse.ArgumentParser()
    p.add_argument('num_drones', nargs='?', type=int, default=8,
                    help='Number of drones (default: 8)')
    p.add_argument('--port', type=int, default=5000,
                    help='Web UI port (default: 5000)')
    return p.parse_args()

FENCE_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'area.txt')
ARUCO_DIR  = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'assets', 'aruco_markers')
WORLD_NAME = 'iris_runway'
ORIGIN_LAT = -35.363262
ORIGIN_LON  = 149.165237
ARGS        = parse_args()
NUM_DRONES  = ARGS.num_drones
WEB_PORT    = ARGS.port

DRONE_NAMES = [f'drone{i+1}' for i in range(NUM_DRONES)]
BASE_PORT   = 14550
PORT_STEP   = 10

# colours for each drone (canvas + indicators)
DRONE_COLORS = [
    '#00cfff','#ff9900','#00ff88','#ff4466',
    '#aa44ff','#ffff00','#ff66cc','#44ffff'
]

app = Flask(__name__)

# ── state ──────────────────────────────────────────────────────────────────
state = {'phase': 'waiting'}

visited      = {n: set() for n in DRONE_NAMES}
drones       = {}
drone_alt    = {}   # relative altitude (m) per drone, kept updated from telemetry
drone_heading= {}   # heading (deg) per drone, kept updated from telemetry
mav          = {}
last_seen    = {}
cruise_alt   = {'value': 10}
cruise_speed = {'value': 3}
mission_running = {'active': False}

# lat/lon/yaw captured the moment each drone is armed — RTL returns here
home_pose    = {n: None for n in DRONE_NAMES}
RTL_TIMEOUT_SECONDS = 120

# battery-swap state
battery_swap_flags = {n: False for n in DRONE_NAMES}   # toggled from the UI
drone_status        = {n: 'idle' for n in DRONE_NAMES}  # 'mission' | 'returning_to_podium' |
                                                          # 'landing' | 'swapping_battery' |
                                                          # 'rearming'
BATTERY_SWAP_SECONDS = 15
LAND_TIMEOUT_SECONDS = 30
REARM_ALT_SETTLE_SECONDS = 4

# ── geometry ───────────────────────────────────────────────────────────────
def parse_fence(path):
    pts = []
    with open(path) as f:
        for line in f:
            if line.startswith('QGC') or not line.strip(): continue
            p = line.split()
            pts.append((float(p[8]), float(p[9])))
    return pts

def pip(lat, lon, poly):
    inside = False; j = len(poly)-1
    for i in range(len(poly)):
        li,loi = poly[i]; lj,loj = poly[j]
        if ((loi>lon)!=(loj>lon)) and (lat < (lj-li)*(lon-loi)/(loj-loi)+li):
            inside = not inside
        j = i
    return inside

def generate_grid(poly):
    lats=[p[0] for p in poly]; lons=[p[1] for p in poly]
    avg_lat=sum(lats)/len(lats)
    dlat=1.0/111320; dlon=1.0/(111320*math.cos(math.radians(avg_lat)))
    cells=[]; lat=min(lats)
    while lat<max(lats):
        lon=min(lons)
        while lon<max(lons):
            if pip(lat+dlat/2, lon+dlon/2, poly):
                cells.append((lat,lon,lat+dlat,lon+dlon))
            lon+=dlon
        lat+=dlat
    return cells

def allocate(cells, n=NUM_DRONES):
    # sort cells by longitude then split into n equal vertical strips
    sorted_idx = sorted(range(len(cells)), key=lambda i: (cells[i][1]+cells[i][3])/2)
    size = len(sorted_idx) // n
    zones = []
    for k in range(n):
        start = k * size
        end   = start + size if k < n-1 else len(sorted_idx)
        zones.append(sorted_idx[start:end])
    return zones   # list of n lists

def snake_path(indices, cells):
    rows={}
    for i in indices:
        rows.setdefault(round(cells[i][0],7),[]).append(i)
    path=[]
    for r,(k,row) in enumerate(sorted(rows.items())):
        row_sorted=sorted(row,key=lambda i:cells[i][1])
        path.extend(row_sorted if r%2==0 else row_sorted[::-1])
    return path

# ── gazebo fence spawner ───────────────────────────────────────────────────
def gps_to_gz(lat,lon):
    return ((lon-ORIGIN_LON)*111320*math.cos(math.radians(ORIGIN_LAT)),
            (lat-ORIGIN_LAT)*111320)

def spawn_sdf(sdf_str):
    with tempfile.NamedTemporaryFile(mode='w',suffix='.sdf',delete=False) as f:
        f.write(sdf_str); fname=f.name
    subprocess.run(['gz','service','-s',f'/world/{WORLD_NAME}/create',
        '--reqtype','gz.msgs.EntityFactory','--reptype','gz.msgs.Boolean',
        '--timeout','5000','--req',f'sdf_filename: "{fname}"'],capture_output=True)
    time.sleep(0.5); os.unlink(fname)

def ensure_aruco_marker(marker_id,size_px=600):
    path=os.path.join(ARUCO_DIR,f'marker_{marker_id}.png')
    if not os.path.exists(path):
        import cv2
        os.makedirs(ARUCO_DIR,exist_ok=True)
        aruco_dict=cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        img=cv2.aruco.generateImageMarker(aruco_dict,marker_id,size_px)
        border=size_px//8
        img=cv2.copyMakeBorder(img,border,border,border,border,
                                cv2.BORDER_CONSTANT,value=255)
        cv2.imwrite(path,img)
    return path

def spawn_fence_in_gazebo(poly):
    gz_pts=[gps_to_gz(la,lo) for la,lo in poly]
    WALL_H,WALL_T=8.0,0.05
    PODIUM_S,PODIUM_H=1.0,0.05
    MARKER_S,MARKER_T=0.8,0.002
    for i in range(len(gz_pts)):
        p1,p2=gz_pts[i],gz_pts[(i+1)%len(gz_pts)]
        mx,my=(p1[0]+p2[0])/2,(p1[1]+p2[1])/2
        length=math.hypot(p2[0]-p1[0],p2[1]-p1[1])
        yaw=math.atan2(p2[1]-p1[1],p2[0]-p1[0])
        spawn_sdf(f"""<?xml version='1.0'?><sdf version='1.9'>
  <model name='fence_wall_{i}'><static>1</static>
    <pose>{mx:.4f} {my:.4f} {WALL_H/2:.4f} 0 0 {yaw:.6f}</pose>
    <link name='link'><visual name='v'><cast_shadows>0</cast_shadows>
      <geometry><box><size>{length:.4f} {WALL_T} {WALL_H}</size></box></geometry>
      <material><ambient>1 0.5 0 0.6</ambient><diffuse>1 0.5 0 0.6</diffuse>
        <emissive>0.4 0.2 0 1</emissive></material>
      <transparency>0.6</transparency></visual></link>
  </model></sdf>""")
    for i,(x,y) in enumerate(gz_pts):
        spawn_sdf(f"""<?xml version='1.0'?><sdf version='1.9'>
  <model name='fence_corner_{i}'><static>1</static>
    <pose>{x:.4f} {y:.4f} {WALL_H/2:.4f} 0 0 0</pose>
    <link name='link'><visual name='v'><cast_shadows>0</cast_shadows>
      <geometry><cylinder><radius>0.15</radius><length>{WALL_H}</length></cylinder></geometry>
      <material><ambient>1 0.2 0 1</ambient><diffuse>1 0.2 0 1</diffuse>
        <emissive>0.6 0.1 0 1</emissive></material></visual></link>
  </model></sdf>""")
        marker_path=ensure_aruco_marker(i%50)
        spawn_sdf(f"""<?xml version='1.0'?><sdf version='1.9'>
  <model name='fence_podium_{i}'><static>1</static>
    <pose>{x:.4f} {y:.4f} {PODIUM_H/2:.4f} 0 0 0</pose>
    <link name='link'><visual name='v'><cast_shadows>0</cast_shadows>
      <geometry><box><size>{PODIUM_S} {PODIUM_S} {PODIUM_H}</size></box></geometry>
      <material><ambient>0.6 0.6 0.6 1</ambient><diffuse>0.6 0.6 0.6 1</diffuse></material>
    </visual></link>
  </model></sdf>""")
        spawn_sdf(f"""<?xml version='1.0'?><sdf version='1.9'>
  <model name='fence_marker_{i}'><static>1</static>
    <pose>{x:.4f} {y:.4f} {PODIUM_H+MARKER_T/2:.4f} 0 0 0</pose>
    <link name='link'><visual name='v'><cast_shadows>0</cast_shadows>
      <geometry><box><size>{MARKER_S} {MARKER_S} {MARKER_T}</size></box></geometry>
      <material><lighting>0</lighting>
        <pbr><metal><albedo_map>{marker_path}</albedo_map></metal></pbr></material>
    </visual></link>
  </model></sdf>""")
    print("Fence spawned in Gazebo")

# ── gazebo random obstacle spawner ─────────────────────────────────────────
OBSTACLE_MIN_HEIGHT = 1.5   # metres
OBSTACLE_MAX_HEIGHT = 6.0
OBSTACLE_MIN_RADIUS = 0.3
OBSTACLE_MAX_RADIUS = 0.8

def random_point_in_poly(poly):
    lats=[p[0] for p in poly]; lons=[p[1] for p in poly]
    while True:
        lat=random.uniform(min(lats),max(lats))
        lon=random.uniform(min(lons),max(lons))
        if pip(lat,lon,poly):
            return lat,lon

def spawn_obstacles_in_gazebo(poly, n):
    for i in range(n):
        lat,lon = random_point_in_poly(poly)
        x,y = gps_to_gz(lat,lon)
        h = random.uniform(OBSTACLE_MIN_HEIGHT, OBSTACLE_MAX_HEIGHT)
        r = random.uniform(OBSTACLE_MIN_RADIUS, OBSTACLE_MAX_RADIUS)
        cr,cg,cb = random.uniform(0.1,1.0),random.uniform(0.1,1.0),random.uniform(0.1,1.0)
        spawn_sdf(f"""<?xml version='1.0'?><sdf version='1.9'>
  <model name='obstacle_{i}'><static>1</static>
    <pose>{x:.4f} {y:.4f} {h/2:.4f} 0 0 0</pose>
    <link name='link'><visual name='v'>
      <geometry><cylinder><radius>{r:.3f}</radius><length>{h:.3f}</length></cylinder></geometry>
      <material><ambient>{cr:.3f} {cg:.3f} {cb:.3f} 1</ambient>
        <diffuse>{cr:.3f} {cg:.3f} {cb:.3f} 1</diffuse></material>
    </visual></link>
  </model></sdf>""")
    print(f"{n} obstacles spawned in Gazebo")

# ── fence loading (called from /load_fence route) ─────────────────────────
def load_fence():
    poly   = parse_fence(FENCE_FILE)
    cells  = generate_grid(poly)
    zones  = allocate(cells)                          # list of NUM_DRONES lists
    paths  = [snake_path(z, cells) for z in zones]
    state.update({'phase':'ready','poly':poly,'cells':cells,
                  'zones':zones,'paths':paths})
    def spawn_world():
        spawn_fence_in_gazebo(poly)
        spawn_obstacles_in_gazebo(poly, NUM_DRONES * 8)
    threading.Thread(target=spawn_world, daemon=True).start()
    sizes = [len(z) for z in zones]
    print(f"Fence loaded: {len(cells)} cells  zones={sizes}")

# ── mavlink ────────────────────────────────────────────────────────────────
def arm_and_takeoff(drone, drone_name, alt=5, record_home=True):
    if record_home and drone_name in drones:
        lat, lon = drones[drone_name]
        home_pose[drone_name] = {'lat': lat, 'lon': lon,
                                  'yaw': drone_heading.get(drone_name, 0.0)}
    drone.set_mode('GUIDED'); time.sleep(0.5)
    drone.mav.command_long_send(drone.target_system,drone.target_component,
        mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,0,1,0,0,0,0,0,0)
    time.sleep(1)
    drone.mav.command_long_send(drone.target_system,drone.target_component,
        mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,0,0,0,0,0,0,0,alt)

def set_yaw(drone, yaw_deg):
    drone.mav.command_long_send(drone.target_system,drone.target_component,
        mavutil.mavlink.MAV_CMD_CONDITION_YAW,0,yaw_deg,0,0,0,0,0,0)

def set_speed(drone, spd):
    drone.mav.command_long_send(drone.target_system,drone.target_component,
        mavutil.mavlink.MAV_CMD_DO_CHANGE_SPEED,0,1,spd,-1,0,0,0,0)

def haversine(la1,lo1,la2,lo2):
    R=6371000; dlat=math.radians(la2-la1); dlon=math.radians(lo2-lo1)
    a=math.sin(dlat/2)**2+math.cos(math.radians(la1))*math.cos(math.radians(la2))*math.sin(dlon/2)**2
    return R*2*math.atan2(math.sqrt(a),math.sqrt(1-a))

def send_pos(drone,lat,lon,alt):
    drone.mav.set_position_target_global_int_send(
        0,drone.target_system,drone.target_component,
        mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
        0b0000111111111000,int(lat*1e7),int(lon*1e7),alt,0,0,0,0,0,0,0,0)

def nearest_podium(lat, lon):
    """Podiums sit at each fence corner (state['poly']). Return the closest one."""
    poly = state.get('poly') or []
    if not poly:
        return lat, lon
    best = min(poly, key=lambda p: haversine(lat, lon, p[0], p[1]))
    return best

def land_drone(drone, lat, lon, yaw=0):
    """Send a LAND command targeted at a specific lat/lon (and yaw) location."""
    drone.mav.command_long_send(drone.target_system, drone.target_component,
        mavutil.mavlink.MAV_CMD_NAV_LAND, 0, 0, 0, 0, yaw, lat, lon, 0)

def battery_swap_routine(drone, drone_name):
    """
    Fly to the nearest podium, land, wait BATTERY_SWAP_SECONDS,
    then re-arm/take off and resume normal mission flight.
    Runs on the same worker thread as run_mission - it blocks that
    drone's mission loop until finished (or cancelled while still en route).
    """
    if drone_name not in drones:
        battery_swap_flags[drone_name] = False
        drone_status[drone_name] = 'mission'
        return

    lat, lon = drones[drone_name]
    plat, plon = nearest_podium(lat, lon)

    # ── fly to the podium ────────────────────────────────────────────────
    drone_status[drone_name] = 'returning_to_podium'
    while mission_running['active'] and battery_swap_flags.get(drone_name):
        send_pos(drone, plat, plon, cruise_alt['value'])
        if drone_name in drones and haversine(drones[drone_name][0], drones[drone_name][1], plat, plon) < 1.5:
            break
        time.sleep(0.3)

    if not (mission_running['active'] and battery_swap_flags.get(drone_name)):
        # cancelled (toggled back off, or mission stopped) before reaching podium
        drone_status[drone_name] = 'mission'
        battery_swap_flags[drone_name] = False
        return

    # ── land at the podium ───────────────────────────────────────────────
    drone_status[drone_name] = 'landing'
    land_drone(drone, plat, plon)
    timeout = time.time() + LAND_TIMEOUT_SECONDS
    while drone_alt.get(drone_name, 99) > 0.3 and time.time() < timeout:
        time.sleep(0.5)

    # ── swap the battery ─────────────────────────────────────────────────
    drone_status[drone_name] = 'swapping_battery'
    time.sleep(BATTERY_SWAP_SECONDS)

    # ── re-arm, take off, resume ────────────────────────────────────────
    drone_status[drone_name] = 'rearming'
    arm_and_takeoff(drone, drone_name, cruise_alt['value'], record_home=False)
    time.sleep(REARM_ALT_SETTLE_SECONDS)
    set_speed(drone, cruise_speed['value'])

    battery_swap_flags[drone_name] = False
    drone_status[drone_name] = 'mission'

def rtl_and_land(drone, drone_name):
    """
    Fly back to the lat/lon recorded when this drone was armed and land
    facing the same heading it had at arm time. Falls back to the
    autopilot's own RTL if no home pose was ever recorded (e.g. drone
    was never armed through this server).
    """
    pose = home_pose.get(drone_name)
    if not pose:
        drone.mav.command_long_send(drone.target_system, drone.target_component,
            mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH, 0, 0, 0, 0, 0, 0, 0, 0)
        return

    lat, lon, yaw = pose['lat'], pose['lon'], pose['yaw']
    drone_status[drone_name] = 'returning_to_launch'
    drone.set_mode('GUIDED')

    timeout = time.time() + RTL_TIMEOUT_SECONDS
    while time.time() < timeout:
        send_pos(drone, lat, lon, cruise_alt['value'])
        if drone_name in drones and haversine(drones[drone_name][0], drones[drone_name][1], lat, lon) < 1.5:
            break
        time.sleep(0.3)

    drone_status[drone_name] = 'landing'
    set_yaw(drone, yaw)
    time.sleep(2)   # give it a moment to rotate onto heading before touchdown
    land_drone(drone, lat, lon, yaw)

    timeout = time.time() + LAND_TIMEOUT_SECONDS
    while drone_alt.get(drone_name, 99) > 0.3 and time.time() < timeout:
        time.sleep(0.5)
    drone_status[drone_name] = 'idle'

def run_mission(drone, path, drone_name):
    cells = state['cells']
    idx = 0
    drone_status[drone_name] = 'mission'
    while mission_running['active']:
        if battery_swap_flags.get(drone_name):
            battery_swap_routine(drone, drone_name)
            continue

        cell = cells[path[idx]]
        t_lat=(cell[0]+cell[2])/2; t_lon=(cell[1]+cell[3])/2
        reached = False
        while mission_running['active'] and not battery_swap_flags.get(drone_name):
            send_pos(drone,t_lat,t_lon,cruise_alt['value'])
            if drone_name in drones:
                if haversine(drones[drone_name][0],drones[drone_name][1],t_lat,t_lon)<1.5:
                    reached = True
                    break
            time.sleep(0.3)
        if reached:
            idx=(idx+1)%len(path)
    drone_status[drone_name] = 'idle'

def mav_thread():
    connections = []
    for i in range(NUM_DRONES):
        port = BASE_PORT + i * PORT_STEP
        print(f"Connecting drone{i+1} on port {port}...")
        conn = mavutil.mavlink_connection(f'udp:127.0.0.1:{port}')
        conn.wait_heartbeat()
        mav[f'd{i+1}'] = conn
        connections.append((DRONE_NAMES[i], conn))
        print(f"drone{i+1} connected")
    print("All drones connected")
    while True:
        for name, drone in connections:
            msg = drone.recv_match(type='GLOBAL_POSITION_INT', blocking=False)
            if msg:
                drones[name] = (msg.lat/1e7, msg.lon/1e7)
                drone_alt[name] = msg.relative_alt/1000.0
                if msg.hdg != 65535:
                    drone_heading[name] = msg.hdg/100.0
                last_seen[name] = time.time()
                if state['phase'] == 'ready':
                    for i,(la,lo,la2,lo2) in enumerate(state['cells']):
                        if la<=drones[name][0]<la2 and lo<=drones[name][1]<lo2:
                            visited[name].add(i)
        time.sleep(0.1)

threading.Thread(target=mav_thread,daemon=True).start()

# ── routes ─────────────────────────────────────────────────────────────────
@app.route('/load_fence', methods=['POST'])
def load_fence_route():
    try:
        load_fence()
        s=state
        return {'status':'ok','msg':f"Fence loaded — {len(s['cells'])} cells",
                'cells':s['cells'],'fence':s['poly'],
                'zones':s['zones'],'paths':s['paths'],
                'colors':[DRONE_COLORS[i % len(DRONE_COLORS)] for i in range(NUM_DRONES)],
                'names':DRONE_NAMES}
    except Exception as e:
        return {'status':'error','msg':str(e)},400

@app.route('/takeoff',methods=['POST'])
def takeoff():
    if 'd1' not in mav: return {'status':'error','msg':'MAVLink not ready'},503
    for i in range(NUM_DRONES):
        threading.Thread(target=arm_and_takeoff,args=(mav[f'd{i+1}'],DRONE_NAMES[i],5),daemon=True).start()
    return {'status':'ok','msg':f'Arming and climbing to 5m ({NUM_DRONES} drones)'}

@app.route('/set_altitude',methods=['POST'])
def set_altitude():
    cruise_alt['value']=float(request.json.get('alt',10))
    return {'status':'ok','msg':f"Cruise alt set to {cruise_alt['value']}m"}

@app.route('/set_speed',methods=['POST'])
def set_speed_route():
    spd=float(request.json.get('speed',3))
    cruise_speed['value']=spd
    for i in range(NUM_DRONES):
        if f'd{i+1}' in mav: set_speed(mav[f'd{i+1}'],spd)
    return {'status':'ok','msg':f"Speed set to {spd} m/s"}

@app.route('/start_mission',methods=['POST'])
def start_mission():
    if 'd1' not in mav: return {'status':'error','msg':'MAVLink not ready'},503
    if state['phase']!='ready': return {'status':'error','msg':'Load fence first'},400
    if mission_running['active']: return {'status':'error','msg':'Already running'}
    mission_running['active']=True
    for i in range(NUM_DRONES):
        set_speed(mav[f'd{i+1}'],cruise_speed['value'])
        threading.Thread(target=run_mission,
            args=(mav[f'd{i+1}'],state['paths'][i],DRONE_NAMES[i]),daemon=True).start()
    return {'status':'ok','msg':f'Mission started ({NUM_DRONES} drones)'}

@app.route('/toggle_battery', methods=['POST'])
def toggle_battery():
    data = request.json or {}
    name = data.get('drone')
    val  = bool(data.get('value'))
    if name not in DRONE_NAMES:
        return {'status':'error','msg':'unknown drone'},400
    battery_swap_flags[name] = val
    if val:
        return {'status':'ok','msg':f'{name}: heading to nearest podium for battery swap'}
    return {'status':'ok','msg':f'{name}: battery swap cancelled'}

@app.route('/rtl',methods=['POST'])
def rtl():
    if 'd1' not in mav: return {'status':'error','msg':'MAVLink not ready'},503
    mission_running['active']=False
    for n in DRONE_NAMES:
        battery_swap_flags[n]=False
    for i in range(NUM_DRONES):
        threading.Thread(target=rtl_and_land,args=(mav[f'd{i+1}'],DRONE_NAMES[i]),daemon=True).start()
    return {'status':'ok','msg':'Mission stopped — returning to arm position'}

@app.route('/stream')
def stream():
    def gen():
        while True:
            try:
                now          = time.time()
                drones_snap  = dict(drones)
                visited_snap = {n: list(visited[n].copy()) for n in DRONE_NAMES}
                online       = {n:(now-last_seen[n])<2.0 for n in list(last_seen)}
                data = {
                    'phase':     state['phase'],
                    'visited':   visited_snap,
                    'drones':    {k:[float(v[0]),float(v[1])] for k,v in drones_snap.items()},
                    'mav_ready': 'd1' in mav,
                    'online':    online,
                    'status':        dict(drone_status),
                    'battery_swap':  dict(battery_swap_flags),
                }
            except Exception as e:
                print(f'SSE build error: {e}')
                data = {'phase': state.get('phase','waiting'), 'visited': {},
                        'drones': {}, 'mav_ready': 'd1' in mav, 'online': {},
                        'status': {}, 'battery_swap': {}}
            yield f'data: {json.dumps(data)}\n\n'
            time.sleep(0.5)
    resp = Response(gen(), mimetype='text/event-stream')
    resp.headers['Cache-Control']     = 'no-cache'
    resp.headers['X-Accel-Buffering'] = 'no'
    resp.headers['Connection']        = 'keep-alive'
    return resp

# ── HTML ───────────────────────────────────────────────────────────────────
HTML = """<!DOCTYPE html>
<html>
<head>
  <title>Swarm Control</title>
  <style>
    *{box-sizing:border-box}
    body{background:#1a1a2e;color:white;font-family:sans-serif;margin:0;
         display:flex;flex-direction:column;align-items:center;padding:20px}
    h2{margin:8px}
    .btn{margin:5px;padding:9px 22px;font-size:14px;font-weight:bold;
         border:none;border-radius:8px;cursor:pointer;color:white}
    .btn:disabled{background:#444!important;cursor:not-allowed;color:#888}
    #loadBtn  {background:#f39c12} #loadBtn:hover{background:#d68910}
    #takeoffBtn{background:#e74c3c} #takeoffBtn:hover{background:#c0392b}
    #startBtn {background:#2980b9} #startBtn:hover{background:#1a6fa0}
    #rtlBtn   {background:#8e44ad} #rtlBtn:hover{background:#6c3483}
    #altBtn   {background:#27ae60} #altBtn:hover{background:#1e8449}
    #spdBtn   {background:#16a085} #spdBtn:hover{background:#0e7060}
    input[type=number]{padding:8px;width:65px;border-radius:8px;font-size:14px;
      border:1px solid #555;background:#222;color:white;text-align:center}
    #controls{display:flex;flex-wrap:wrap;gap:4px;justify-content:center;margin:8px}
    #phase1{background:#223;border:1px solid #446;border-radius:10px;
            padding:20px;max-width:520px;text-align:left;margin:16px 0}
    #phase1 code{background:#111;padding:3px 7px;border-radius:4px;font-size:13px}
    #status{font-size:12px;color:#aaa;margin:4px;min-height:16px}
    .legend{display:flex;gap:14px;font-size:12px;flex-wrap:wrap;justify-content:center;margin:6px}
    .dot{width:12px;height:12px;border-radius:2px;display:inline-block;margin-right:4px;vertical-align:middle}
    canvas{border:1px solid #444;background:#111;margin-top:6px}
    .badge{display:inline-block;background:#333;border-radius:12px;
           padding:2px 10px;font-size:12px;margin:2px}
    #mavStatus{font-size:12px;margin:4px}
    .drone-indicator{display:inline-flex;align-items:center;gap:6px;
      background:#222;border:1px solid #444;border-radius:20px;
      padding:4px 12px;margin:3px;font-size:13px;font-weight:bold}
    .led{width:12px;height:12px;border-radius:50%;display:inline-block;
      box-shadow:0 0 6px currentColor;transition:background 0.4s}
    .led.on {background:#2ecc71;color:#2ecc71}
    .led.off{background:#555;color:#555;box-shadow:none}
    #droneStatus{display:flex;flex-wrap:wrap;justify-content:center;margin:6px 0}
    .switch{position:relative;display:inline-block;width:34px;height:18px;margin-left:2px}
    .switch input{opacity:0;width:0;height:0}
    .slider{position:absolute;cursor:pointer;top:0;left:0;right:0;bottom:0;
      background:#555;transition:.25s;border-radius:18px}
    .slider:before{position:absolute;content:"";height:14px;width:14px;left:2px;bottom:2px;
      background:white;transition:.25s;border-radius:50%}
    .switch input:checked + .slider{background:#e67e22}
    .switch input:checked + .slider:before{transform:translateX(16px)}
    .statlbl{font-size:10px;color:#f39c12;font-weight:normal;white-space:nowrap}
  </style>
</head>
<body>
  <h2>Swarm Grid Control</h2>
  <div id="mavStatus">MAVLink: <span id="mavBadge" style="color:#e74c3c">Connecting...</span></div>
  <div id="droneStatus"></div>

  <!-- Phase 1: fence setup -->
  <div id="phase1">
    <b>Step 1 — Draw fence in MAVProxy console:</b><br><br>
    <code>fence list</code><br>
    <code>fence draw inc</code> &nbsp;← click 4 corners on map<br>
    <code>fence save {{fence_file}}</code><br><br>
    <b>Step 2 — Load it here:</b><br><br>
    <button class="btn" id="loadBtn" onclick="loadFence()">Load Fence</button>
    <span id="loadStatus" style="font-size:12px;color:#aaa;margin-left:8px"></span>
  </div>

  <!-- Phase 2: controls + canvas (hidden until fence loaded) -->
  <div id="phase2" style="display:none;flex-direction:column;align-items:center">
    <div class="legend" id="legend">
      <span><span class="dot" style="background:#00ff66"></span>Visited</span>
    </div>
    <div id="controls">
      <button class="btn" id="takeoffBtn" onclick="doTakeoff()">ARM & TAKEOFF (5m)</button>
      <input id="altInput" type="number" value="10" min="2" max="100" title="Alt (m)"/>
      <button class="btn" id="altBtn" onclick="setAlt()">Set Alt</button>
      <input id="spdInput" type="number" value="3" min="0.5" max="15" step="0.5" title="Speed (m/s)"/>
      <button class="btn" id="spdBtn" onclick="setSpd()">Set Speed</button>
      <button class="btn" id="startBtn" onclick="startMission()">START MISSION</button>
      <button class="btn" id="rtlBtn" onclick="doRTL()">RTL</button>
    </div>
    <div id="status"></div>
    <div id="statsBar" style="font-size:12px;color:#ccc;margin:4px"></div>
    <canvas id="c" width="640" height="620"></canvas>
  </div>

<script>
  var NUM = {{num_drones}};
  var COLORS = {{colors|safe}};
  var NAMES  = {{names|safe}};
  var cells=[],fence=[],zones=[],paths=[];
  var W=640,H=640,PAD=55;
  var minLat,maxLat,minLon,maxLon;

  // build drone indicators dynamically (led, name, online label, battery-swap switch, status)
  (function(){
    var ds=document.getElementById('droneStatus');
    NAMES.forEach(function(name,i){
      var d=document.createElement('div'); d.className='drone-indicator';
      d.innerHTML=
        '<span class="led off" id="led_'+name+'"></span>'+
        '<span style="color:'+COLORS[i]+'">D'+(i+1)+'</span>'+
        '<span id="lbl_'+name+'" style="color:#888;font-size:11px">offline</span>'+
        '<label class="switch" title="Toggle for battery swap">'+
          '<input type="checkbox" id="bat_'+name+'" onchange="toggleBattery(\\''+name+'\\',this.checked)">'+
          '<span class="slider"></span>'+
        '</label>'+
        '<span class="statlbl" id="statlbl_'+name+'"></span>';
      ds.appendChild(d);
    });
  })();

  function tx(lon){return PAD+(lon-minLon)/(maxLon-minLon)*(W-2*PAD);}
  function ty(lat){return H-PAD-(lat-minLat)/(maxLat-minLat)*(H-2*PAD);}
  function cx(i){return tx((cells[i][1]+cells[i][3])/2);}
  function cy(i){return ty((cells[i][0]+cells[i][2])/2);}

  function initBounds(){
    var lats=fence.map(p=>p[0]).concat(cells.flatMap(c=>[c[0],c[2]]));
    var lons=fence.map(p=>p[1]).concat(cells.flatMap(c=>[c[1],c[3]]));
    minLat=Math.min(...lats);maxLat=Math.max(...lats);
    minLon=Math.min(...lons);maxLon=Math.max(...lons);
  }

  function hexToRgba(hex,a){
    var r=parseInt(hex.slice(1,3),16),g=parseInt(hex.slice(3,5),16),b=parseInt(hex.slice(5,7),16);
    return 'rgba('+r+','+g+','+b+','+a+')';
  }

  function drawArrow(ctx,x1,y1,x2,y2,col){
    ctx.strokeStyle=col;ctx.lineWidth=1.2;
    ctx.beginPath();ctx.moveTo(x1,y1);ctx.lineTo(x2,y2);ctx.stroke();
    var a=Math.atan2(y2-y1,x2-x1),L=6;
    ctx.beginPath();ctx.moveTo(x2,y2);
    ctx.lineTo(x2-L*Math.cos(a-0.4),y2-L*Math.sin(a-0.4));
    ctx.lineTo(x2-L*Math.cos(a+0.4),y2-L*Math.sin(a+0.4));
    ctx.closePath();ctx.fillStyle=col;ctx.fill();
  }

  // build cell→drone lookup
  var cellDrone=[];
  function buildLookup(){
    cellDrone=new Array(cells.length).fill(-1);
    zones.forEach(function(zone,di){ zone.forEach(function(ci){ cellDrone[ci]=di; }); });
  }

  function draw(visited,dr){
    if(!fence||!fence.length||!cells||!cells.length) return;
    var cv=document.getElementById('c'),ctx=cv.getContext('2d');
    ctx.clearRect(0,0,W,H);

    cells.forEach(function(c,i){
      var x=tx(c[1]),y=ty(c[2]),w=tx(c[3])-tx(c[1]),h=ty(c[0])-ty(c[2]);
      var di=cellDrone[i], col=di>=0?COLORS[di]:'#888';
      var isV=NAMES.some(function(n){ return visited[n]&&visited[n].includes(i); });
      ctx.fillStyle=isV?'rgba(0,255,102,0.55)':hexToRgba(col,0.25);
      ctx.strokeStyle=isV?'#0f6':hexToRgba(col,0.8);
      ctx.fillRect(x,y,w,h); ctx.strokeRect(x,y,w,h);
      // visit order number
      var ord=-1;
      paths.forEach(function(p,pi){ var idx=p.indexOf(i); if(idx>=0) ord=idx+1; });
      if(ord>0){
        ctx.fillStyle='rgba(255,255,255,0.65)';ctx.font='8px sans-serif';
        ctx.textAlign='center';ctx.fillText(ord,x+w/2,y+h/2+3);
      }
    });

    // path arrows per drone
    paths.forEach(function(path,di){
      var col=hexToRgba(COLORS[di],0.75);
      for(var i=0;i<path.length-1;i++)
        drawArrow(ctx,cx(path[i]),cy(path[i]),cx(path[i+1]),cy(path[i+1]),col);
    });

    // fence + podium markers at each corner
    ctx.beginPath();ctx.moveTo(tx(fence[0][1]),ty(fence[0][0]));
    fence.forEach(p=>ctx.lineTo(tx(p[1]),ty(p[0])));
    ctx.closePath();ctx.strokeStyle='yellow';ctx.lineWidth=2;ctx.stroke();ctx.lineWidth=1;
    fence.forEach(function(p){
      ctx.beginPath();ctx.arc(tx(p[1]),ty(p[0]),5,0,2*Math.PI);
      ctx.fillStyle='rgba(200,200,200,0.9)';ctx.fill();
      ctx.strokeStyle='#e67e22';ctx.stroke();
    });

    // drone dots
    Object.entries(dr).forEach(function([name,pos]){
      var idx=NAMES.indexOf(name), col=idx>=0?COLORS[idx]:'white';
      ctx.beginPath();ctx.arc(tx(pos[1]),ty(pos[0]),9,0,2*Math.PI);
      ctx.fillStyle=col;ctx.fill();
      ctx.strokeStyle='white';ctx.lineWidth=2;ctx.stroke();ctx.lineWidth=1;
      ctx.fillStyle='white';ctx.font='bold 10px sans-serif';ctx.textAlign='left';
      ctx.fillText('D'+(idx+1),tx(pos[1])+12,ty(pos[0])+4);
    });
  }

  function status(msg){document.getElementById('status').innerText=msg;}
  function post(url,body){
    return fetch(url,{method:'POST',headers:{'Content-Type':'application/json'},
      body:JSON.stringify(body||{})}).then(r=>r.json());
  }

  function loadFence(){
    document.getElementById('loadStatus').innerText='Loading...';
    post('/load_fence').then(function(d){
      if(d.status!='ok'){document.getElementById('loadStatus').innerText=d.msg;return;}
      cells=d.cells;fence=d.fence;zones=d.zones;paths=d.paths;
      COLORS=d.colors;NAMES=d.names;
      buildLookup(); initBounds();
      // build legend
      var leg=document.getElementById('legend');
      NAMES.forEach(function(n,i){
        var s=document.createElement('span');
        s.innerHTML='<span class="dot" style="background:'+COLORS[i]+'"></span>D'+(i+1)+' zone';
        leg.appendChild(s);
      });
      document.getElementById('phase1').style.display='none';
      document.getElementById('phase2').style.display='flex';
      draw({},{});
    }).catch(()=>document.getElementById('loadStatus').innerText='Error loading fence');
  }

  function doTakeoff(){
    var btn=document.getElementById('takeoffBtn');
    btn.disabled=true;btn.innerText='Taking off...';
    post('/takeoff').then(d=>{status(d.msg);btn.innerText='Airborne';});
  }
  function setAlt(){
    var alt=parseFloat(document.getElementById('altInput').value);
    if(isNaN(alt)||alt<2){status('Invalid altitude');return;}
    post('/set_altitude',{alt}).then(d=>status(d.msg));
  }
  function setSpd(){
    var spd=parseFloat(document.getElementById('spdInput').value);
    if(isNaN(spd)||spd<0.5){status('Invalid speed');return;}
    post('/set_speed',{speed:spd}).then(d=>status(d.msg));
  }
  function startMission(){
    var btn=document.getElementById('startBtn');
    btn.disabled=true;btn.innerText='Mission Running...';
    post('/start_mission').then(d=>{
      status(d.msg);
      if(d.status!='ok'){btn.disabled=false;btn.innerText='START MISSION';}
    });
  }
  function toggleBattery(name,checked){
    post('/toggle_battery',{drone:name,value:checked}).then(d=>status(d.msg));
  }
  var rtlActive=false;
  function doRTL(){
    rtlActive=!rtlActive;
    var btn=document.getElementById('rtlBtn');
    if(rtlActive){
      btn.style.background='#e74c3c';btn.innerText='CANCEL RTL';
      post('/rtl').then(d=>status(d.msg));
      var sb=document.getElementById('startBtn');
      sb.disabled=false;sb.innerText='START MISSION';
      // RTL clears all battery-swap flags server-side; reflect that in the switches
      NAMES.forEach(function(name){
        var bat=document.getElementById('bat_'+name);
        if(bat) bat.checked=false;
      });
    } else { btn.style.background='#8e44ad';btn.innerText='RTL';status('RTL cancelled'); }
  }

  loadFence();

  var es=new EventSource('/stream');
  es.onmessage=function(e){
    var d=JSON.parse(e.data);
    document.getElementById('mavBadge').innerText=d.mav_ready?'Connected':'Connecting...';
    document.getElementById('mavBadge').style.color=d.mav_ready?'#2ecc71':'#e74c3c';

    NAMES.forEach(function(name){
      var on=d.online&&d.online[name];
      var led=document.getElementById('led_'+name);
      var lbl=document.getElementById('lbl_'+name);
      if(led){ led.className='led '+(on?'on':'off');
        lbl.innerText=on?'online':'offline';lbl.style.color=on?'#2ecc71':'#888'; }

      var st=d.status&&d.status[name];
      var statlbl=document.getElementById('statlbl_'+name);
      if(statlbl){
        statlbl.innerText=(st&&st!=='mission'&&st!=='idle')?st.replace(/_/g,' '):'';
      }

      var bat=document.getElementById('bat_'+name);
      if(bat&&d.battery_swap){ bat.checked=!!d.battery_swap[name]; }
    });

    if(d.phase=='ready'&&cells.length>0){
      draw(d.visited,d.drones);
      var total=NAMES.reduce(function(s,n){return s+(d.visited[n]?d.visited[n].length:0);},0);
      var parts=NAMES.map(function(n,i){
        return 'D'+(i+1)+': <b>'+(d.visited[n]?d.visited[n].length:0)+'</b>/'+zones[i].length;
      });
      document.getElementById('statsBar').innerHTML=parts.join(' &nbsp;|&nbsp; ')+
        ' &nbsp;|&nbsp; Total: <b>'+total+'</b>/'+cells.length;
    }
  };
</script>
</body>
</html>"""

@app.route('/')
def index():
    return render_template_string(HTML,
        num_drones=NUM_DRONES,
        colors=json.dumps([DRONE_COLORS[i % len(DRONE_COLORS)] for i in range(NUM_DRONES)]),
        names=json.dumps(DRONE_NAMES),
        fence_file=FENCE_FILE)

if __name__ == '__main__':
    import signal,sys
    signal.signal(signal.SIGINT,lambda s,f:sys.exit(0))
    app.run(port=WEB_PORT,debug=False,use_reloader=False,threaded=True)