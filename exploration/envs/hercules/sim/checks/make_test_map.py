"""make_test_map.py <out.json> <n_objects> <cyl_fraction> <tilt_fraction>: synthetic test map, 180 x 180 m, streets free. maps/test_map.json = 60 0.35 0.4"""
import json, sys, numpy as np
out, n, cf, tf = sys.argv[1], int(sys.argv[2]), float(sys.argv[3]), float(sys.argv[4]); r = np.random.default_rng(1); B = []; H = 90.0
for i, (x, y, sx, sy) in enumerate(((0, -H - .25, 181, .5), (0, H + .25, 181, .5), (-H - .25, 0, .5, 180), (H + .25, 0, .5, 180))): B.append(dict(name='border_%d' % i, kind='border', center=[x, y, 3], size=[sx, sy, 6], yaw_deg=0.0))
blocks = [(x, y) for x in np.arange(-75, 76, 30) for y in np.arange(-75, 76, 30)]                       # 22 x 22 m blocks, 8 m streets
for i, (x, y) in enumerate(blocks): sx, sy, h = r.uniform(9, 14), r.uniform(9, 14), r.uniform(4, 14); B.append(dict(name='building_%03d' % i, kind='building', center=[x, y, h / 2], size=[sx, sy, h], yaw_deg=float(r.uniform(-8, 8))))
i = 0
while len(B) < n:
    x, y = blocks[i % len(blocks)]; e = r.choice(4); s, t = r.uniform(-10, 10), 9.6; px, py = ((x + s, y + t), (x + s, y - t), (x + t, y + s), (x - t, y + s))[e]; k = r.random(); i += 1
    if k < cf: d, h = r.uniform(.12, .9), r.uniform(2.5, 7); b = dict(name='pole_%03d' % i, kind='pole', shape='cylinder', center=[px, py, h / 2], size=[d, d, h], yaw_deg=0.0)
    elif k < cf + .3: b = dict(name='kerb_%03d' % i, kind='kerb', center=[px, py, .06], size=[2.5, .2, .12], yaw_deg=float(90 * (e > 1)))
    else: h = r.uniform(.6, 2.2); b = dict(name='thing_%03d' % i, kind='thing', center=[px, py, h / 2], size=[r.uniform(.5, 4), r.uniform(.5, 1.6), h], yaw_deg=float(r.uniform(-30, 30)))
    if r.random() < tf: b['pitch_deg'] = float(r.uniform(-15, 15)); b['roll_deg'] = float(r.uniform(-10, 10))
    b['center'] = [float(c) for c in b['center']]; b['size'] = [float(c) for c in b['size']]; B.append(b)
for b in B: b['center'] = [float(c) for c in b['center']]; b['size'] = [float(c) for c in b['size']]
json.dump(dict(name='test_map', units='m, z up', ground=dict(kind='plane', z=0.0), bounds=[-H, -H, H, H], boxes=B, starts=dict(robot1_husky=[-60., -30., 0.], robot2_go2=[60., 0., -90.], robot3_drone=[0., 60., 0.])), open(out, 'w'), indent=1)
print(len(B), 'objects', sum(b.get('shape') == 'cylinder' for b in B), 'cylinders')
