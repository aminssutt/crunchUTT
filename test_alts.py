import json, urllib.request
req = urllib.request.Request('http://localhost:8765/generate-scenario',
    data=json.dumps({'type': 'mixed_random', 'seed': 42}).encode(),
    headers={'Content-Type': 'application/json'}, method='POST')
d = json.loads(urllib.request.urlopen(req).read())
a = d['scenario']['alternatives']
print(f"Features : {len(d['scenario']['features'])}")
print(f"Grille   : {a['grid']['size']}x{a['grid']['size']}")
print("Chemins candidats :")
for p in a['paths']:
    print(f"  {p['name']:12s} {p['label']:24s} L={p['length_m']:6.2f}m  cout={p['total_cost']:7.1f}")
