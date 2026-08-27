import math
import subprocess
import tempfile
import os

FENCE_FILE = '/hdd/projects/swarm/area.txt'
WORLD_NAME = 'iris_runway'

# Must match spherical_coordinates in the SDF world file
ORIGIN_LAT = -35.363262
ORIGIN_LON = 149.165237

WALL_HEIGHT    = 8.0   # metres tall
WALL_THICKNESS = 0.05  # thin visual wall

def parse_fence(path):
    pts = []
    with open(path) as f:
        for line in f:
            if line.startswith('QGC') or not line.strip(): continue
            p = line.split()
            pts.append((float(p[8]), float(p[9])))
    return pts

def gps_to_gz(lat, lon):
    # Gazebo X = East, Y = North
    x = (lon - ORIGIN_LON) * 111320 * math.cos(math.radians(ORIGIN_LAT))
    y = (lat - ORIGIN_LAT) * 111320
    return x, y

def spawn_sdf(sdf_str):
    with tempfile.NamedTemporaryFile(mode='w', suffix='.sdf', delete=False) as f:
        f.write(sdf_str)
        fname = f.name
    result = subprocess.run(
        ['gz', 'service', '-s', f'/world/{WORLD_NAME}/create',
         '--reqtype', 'gz.msgs.EntityFactory',
         '--reptype', 'gz.msgs.Boolean',
         '--timeout', '5000',
         '--req', f'sdf_filename: "{fname}"'],
        capture_output=True, text=True
    )
    os.unlink(fname)
    return result.returncode == 0

poly   = parse_fence(FENCE_FILE)
gz_pts = [gps_to_gz(lat, lon) for lat, lon in poly]

# spawn a wall for each fence edge
for i in range(len(gz_pts)):
    p1 = gz_pts[i]
    p2 = gz_pts[(i + 1) % len(gz_pts)]
    mx     = (p1[0] + p2[0]) / 2
    my     = (p1[1] + p2[1]) / 2
    length = math.hypot(p2[0] - p1[0], p2[1] - p1[1])
    yaw    = math.atan2(p2[1] - p1[1], p2[0] - p1[0])

    sdf = f"""<?xml version='1.0'?>
<sdf version='1.9'>
  <model name='fence_wall_{i}'>
    <static>1</static>
    <pose>{mx:.4f} {my:.4f} {WALL_HEIGHT/2:.4f} 0 0 {yaw:.6f}</pose>
    <link name='link'>
      <visual name='visual'>
        <cast_shadows>0</cast_shadows>
        <geometry>
          <box><size>{length:.4f} {WALL_THICKNESS} {WALL_HEIGHT:.1f}</size></box>
        </geometry>
        <material>
          <ambient>1.0 0.5 0.0 0.6</ambient>
          <diffuse>1.0 0.5 0.0 0.6</diffuse>
          <emissive>0.4 0.2 0.0 1.0</emissive>
          <specular>0.1 0.1 0.1 1.0</specular>
        </material>
      </visual>
    </link>
  </model>
</sdf>"""

    ok = spawn_sdf(sdf)
    print(f"Wall {i}: {'OK' if ok else 'FAILED'}  midpoint=({mx:.2f}, {my:.2f})  len={length:.2f}m  yaw={math.degrees(yaw):.1f}°")

# spawn a small cylinder at each corner
for i, (x, y) in enumerate(gz_pts):
    sdf = f"""<?xml version='1.0'?>
<sdf version='1.9'>
  <model name='fence_corner_{i}'>
    <static>1</static>
    <pose>{x:.4f} {y:.4f} {WALL_HEIGHT/2:.4f} 0 0 0</pose>
    <link name='link'>
      <visual name='visual'>
        <cast_shadows>0</cast_shadows>
        <geometry>
          <cylinder><radius>0.15</radius><length>{WALL_HEIGHT:.1f}</length></cylinder>
        </geometry>
        <material>
          <ambient>1.0 0.2 0.0 1.0</ambient>
          <diffuse>1.0 0.2 0.0 1.0</diffuse>
          <emissive>0.6 0.1 0.0 1.0</emissive>
        </material>
      </visual>
    </link>
  </model>
</sdf>"""
    ok = spawn_sdf(sdf)
    print(f"Corner {i}: {'OK' if ok else 'FAILED'}  pos=({x:.2f}, {y:.2f})")

print("Done.")
