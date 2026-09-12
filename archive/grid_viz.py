import math
import webbrowser
import json

FENCE_FILE = '/hdd/projects/swarm/area.txt'
OUT_HTML   = '/hdd/projects/swarm/grid.html'

def parse_fence(path):
    points = []
    with open(path) as f:
        for line in f:
            if line.startswith('QGC') or not line.strip():
                continue
            p = line.split()
            points.append((float(p[8]), float(p[9])))
    return points

def point_in_polygon(lat, lon, poly):
    inside = False
    j = len(poly) - 1
    for i in range(len(poly)):
        li, loi = poly[i]
        lj, loj = poly[j]
        if ((loi > lon) != (loj > lon)) and \
           (lat < (lj - li) * (lon - loi) / (loj - loi) + li):
            inside = not inside
        j = i
    return inside

def generate_grid(poly):
    lats = [p[0] for p in poly]
    lons = [p[1] for p in poly]
    avg_lat = sum(lats) / len(lats)
    dlat = 1.0 / 111320
    dlon = 1.0 / (111320 * math.cos(math.radians(avg_lat)))
    cells = []
    lat = min(lats)
    while lat < max(lats):
        lon = min(lons)
        while lon < max(lons):
            if point_in_polygon(lat + dlat/2, lon + dlon/2, poly):
                cells.append([[lat, lon], [lat+dlat, lon],
                               [lat+dlat, lon+dlon], [lat, lon+dlon]])
            lon += dlon
        lat += dlat
    return cells

poly  = parse_fence(FENCE_FILE)
cells = generate_grid(poly)
print(f"Fence: {len(poly)} pts  Grid: {len(cells)} cells")

html = f"""<!DOCTYPE html>
<html>
<head><title>Grid</title></head>
<body style="background:#222;display:flex;justify-content:center;align-items:center;height:100vh;margin:0">
<canvas id="c" width="600" height="600"></canvas>
<script>
  var poly  = {json.dumps(poly)};
  var cells = {json.dumps(cells)};

  var allLats = poly.map(p=>p[0]).concat(cells.flatMap(c=>c.map(p=>p[0])));
  var allLons = poly.map(p=>p[1]).concat(cells.flatMap(c=>c.map(p=>p[1])));
  var minLat=Math.min(...allLats), maxLat=Math.max(...allLats);
  var minLon=Math.min(...allLons), maxLon=Math.max(...allLons);

  var W=600, H=600, PAD=40;
  function tx(lon){{ return PAD + (lon-minLon)/(maxLon-minLon)*(W-2*PAD); }}
  function ty(lat){{ return H-PAD - (lat-minLat)/(maxLat-minLat)*(H-2*PAD); }}

  var cv=document.getElementById('c');
  var ctx=cv.getContext('2d');

  // grid cells
  cells.forEach(function(c){{
    ctx.beginPath();
    ctx.moveTo(tx(c[0][1]),ty(c[0][0]));
    c.forEach(p=>ctx.lineTo(tx(p[1]),ty(p[0])));
    ctx.closePath();
    ctx.fillStyle='rgba(0,150,255,0.3)';
    ctx.fill();
    ctx.strokeStyle='#0af';
    ctx.lineWidth=1;
    ctx.stroke();
  }});

  // fence boundary
  ctx.beginPath();
  ctx.moveTo(tx(poly[0][1]),ty(poly[0][0]));
  poly.forEach(p=>ctx.lineTo(tx(p[1]),ty(p[0])));
  ctx.closePath();
  ctx.strokeStyle='red';
  ctx.lineWidth=2;
  ctx.stroke();

  // cell count label
  ctx.fillStyle='white';
  ctx.font='16px sans-serif';
  ctx.fillText('Cells: {len(cells)}', 10, 20);
</script>
</body>
</html>"""

with open(OUT_HTML, 'w') as f:
    f.write(html)

webbrowser.open('file://' + OUT_HTML)
