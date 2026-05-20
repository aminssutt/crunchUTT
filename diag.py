"""Diagnostic alignement JSON / Gazebo / canvas."""
import json, re, pathlib

j = json.load(open("/tmp/ugv_runtime_scenario.json"))
print(f"=== JSON ({len(j['features'])} features) ===")
from collections import Counter
print("By type:", Counter(f['type'] for f in j['features']))
print()
for f in j['features']:
    print(f"  {f['type']:9s} ({f['x']:+6.2f}, {f['y']:+6.2f}) r={f['radius']:.2f} sev={f['severity']:.2f}")

world = pathlib.Path("/tmp/ugv_runtime_world.world").read_text()
print()
print("=== Gazebo .world ===")
models = re.findall(r'<model name="([^"]+)">', world)
features = [m for m in models if any(m.startswith(k) for k in ('tree_','rock_','water_','mountain_','hole_','mud_'))]
print(f"Gazebo feature models: {len(features)}")
print("By prefix:", Counter(m.split('_')[0] for m in features))

# Extract pose for each
poses = re.findall(r'<model name="([^"]+)">.*?<pose>([^<]+)</pose>', world, re.DOTALL)
print()
print("Premieres poses Gazebo (vs JSON):")
for name, pose in poses[:8]:
    parts = pose.split()
    x, y = float(parts[0]), float(parts[1])
    print(f"  {name:15s} ({x:+6.2f}, {y:+6.2f})")
