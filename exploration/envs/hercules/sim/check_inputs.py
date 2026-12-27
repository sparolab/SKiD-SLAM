#!/usr/bin/env python3
"""check_inputs.py map|preset FILE: is the file valid for the simulator? The map rules are those of HerculesHub.cpp (loadMap), mj_world.py and launch_sim.py.
Prints one line. Exit 0 valid, 1 not. Host Python, standard library only."""
import json, sys

def num(v, n=None):
    ok = lambda x: isinstance(x, (int, float)) and not isinstance(x, bool) and abs(x) < 1e9
    return ok(v) if n is None else isinstance(v, list) and len(v) == n and all(map(ok, v))

def check_map(m):
    if not isinstance(m, dict): return 'the file is not a JSON object'
    if not isinstance(m.get('boxes', []), list): return '"boxes" is not a list'
    if 'bounds' in m and not num(m['bounds'], 4): return '"bounds" must be [x min, y min, x max, y max]'
    if 'ground' in m and not (isinstance(m['ground'], dict) and num(m['ground'].get('z', 0.0))): return '"ground" must be {"z": number}'
    for i, b in enumerate(m.get('boxes', [])):
        n = 'object %d' % i
        if not isinstance(b, dict): return n + ' is not a JSON object'
        n += ' (%s)' % b.get('name', 'no name')
        if not num(b.get('center'), 3): return n + ': "center" must be three numbers'
        if not num(b.get('size'), 3) or min(b['size']) <= 0: return n + ': "size" must be three positive numbers'
        if b.get('shape', 'box') not in ('box', 'cylinder'): return n + ': "shape" must be box or cylinder'
        if b.get('shape') == 'cylinder' and abs(b['size'][0] - b['size'][1]) >= 1e-9: return n + ': a cylinder needs size [diameter, diameter, height]'
        for k in ('yaw_deg', 'pitch_deg', 'roll_deg'):
            if not num(b.get(k, 0.0)): return n + ': "%s" must be a number' % k
    if not isinstance(m.get('starts', {}), dict): return '"starts" is not a JSON object'
    for k, v in m.get('starts', {}).items():
        if k in ('robot1_husky', 'robot2_go2', 'robot3_drone') and not (num(v, 3) or num(v, 4)): return 'start of %s must be [x, y, yaw_deg] or [x, y, yaw_deg, ground_z]' % k

def check_preset(p):
    if not isinstance(p, dict) or not isinstance(p.get('robots'), dict): return 'the preset has no "robots"'
    for r, x in p['robots'].items():
        if r not in ('husky', 'go2', 'drone') or not isinstance(x, dict) or set(x) - {'imu', 'lidar'}: return 'unknown entry for "%s"' % r

if __name__ == '__main__':
    kind, path = sys.argv[1:3]
    try: j = json.load(open(path))
    except (OSError, ValueError) as e: print('%s: %s' % (path, e)); sys.exit(1)
    bad = (check_map if kind == 'map' else check_preset)(j)
    print('%s: %s' % (path, bad) if bad else '%s, %d objects' % (j.get('name', path), len(j.get('boxes', []))) if kind == 'map' else str(j.get('name', path)))
    sys.exit(1 if bad else 0)
