"""Helpers for spawning static models into a running `gz sim` world."""

import os
import subprocess
import tempfile
import time


def spawn_sdf(world_name, sdf_str):
    with tempfile.NamedTemporaryFile(mode='w', suffix='.sdf', delete=False) as f:
        f.write(sdf_str)
        fname = f.name
    subprocess.run(['gz', 'service', '-s', f'/world/{world_name}/create',
        '--reqtype', 'gz.msgs.EntityFactory', '--reptype', 'gz.msgs.Boolean',
        '--timeout', '5000', '--req', f'sdf_filename: "{fname}"'], capture_output=True)
    time.sleep(0.5)
    os.unlink(fname)


def spawn_cylinder(world_name, name, x, y, height, radius, rgb):
    """Spawn a single static colored cylinder (e.g. a tree or obstacle)."""
    cr, cg, cb = rgb
    spawn_sdf(world_name, f"""<?xml version='1.0'?><sdf version='1.9'>
  <model name='{name}'><static>1</static>
    <pose>{x:.4f} {y:.4f} {height / 2:.4f} 0 0 0</pose>
    <link name='link'><visual name='v'>
      <geometry><cylinder><radius>{radius:.3f}</radius><length>{height:.3f}</length></cylinder></geometry>
      <material><ambient>{cr:.3f} {cg:.3f} {cb:.3f} 1</ambient>
        <diffuse>{cr:.3f} {cg:.3f} {cb:.3f} 1</diffuse></material>
    </visual></link>
  </model></sdf>""")
