def load_area(filepath):
    points = []
    with open(filepath) as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith('#'):
                continue
            parts = line.split()
            if len(parts) >= 2:
                points.append((float(parts[0]), float(parts[1])))
    return points

area = load_area('/hdd/projects/swarm/area.txt')
print("Area points:")
for lat, lon in area:
    print(f"  lat={lat}, lon={lon}")
