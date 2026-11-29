#!/usr/bin/env python3
"""How much of the robot-box height band around the rover is observed in a voxblox map.

Prints a polar table (range x bearing relative to the rover heading) of the share of voxels in the
band [z0 + lo, z0 + hi] that are observed (weight > 0), and of those, occupied (|d| < voxel).
python3 band_coverage.py <map.vxblx> <x> <y> <z_ground> <yaw> [lo hi]"""
import math, sys
import numpy as np
sys.path.insert(0, __file__.rsplit('/', 1)[0])
from compare_vxblx import load_raw
path, x0, y0, zg, yaw = sys.argv[1], *map(float, sys.argv[2:6])
lo, hi = (float(sys.argv[6]), float(sys.argv[7])) if len(sys.argv) > 7 else (0.4, 1.0)
blocks, vs, vps = load_raw(path)
pts, w, d = [], [], []
idx = np.indices((vps, vps, vps)).reshape(3, -1).T          # voxblox linear index = x + y*vps + z*vps^2
off = (idx[:, [0, 1, 2]] + 0.5) * vs
for (ox, oy, oz), vox in blocks.items():
    c = off + [ox, oy, oz]
    pts.append(c); d.append(vox[:, 0].view(np.float32)); w.append(vox[:, 1].view(np.float32))
P = np.concatenate(pts); W = np.concatenate(w); D = np.concatenate(d)
rel = P - [x0, y0, 0]
r = np.hypot(rel[:, 0], rel[:, 1]); b = (np.degrees(np.arctan2(rel[:, 1], rel[:, 0]) - math.degrees(yaw)) + 180) % 360 - 180
band = (P[:, 2] > zg + lo) & (P[:, 2] < zg + hi)
rb = [0, 2, 4, 6, 10, 15]; bb = [(-180, -110), (-110, -30), (-30, 30), (30, 110), (110, 180)]
print(f'band {lo}-{hi} m above ground; observed share (occupied share) per cell; bearing 0 = heading')
print('range  ' + ''.join(f'{a:>5}..{c:<5}' for a, c in bb))
for i in range(len(rb) - 1):
    row = f'{rb[i]:>2}-{rb[i+1]:<3} '
    for a, c in bb:
        m = band & (r >= rb[i]) & (r < rb[i + 1]) & (b >= a) & (b < c)
        # voxels never allocated count as unknown: estimate cell volume in voxels
        area = math.pi * (rb[i + 1] ** 2 - rb[i] ** 2) * (c - a) / 360.0
        n_tot = area * (hi - lo) / vs ** 3
        obs = int((W[m] > 0).sum()); occ = int(((W[m] > 0) & (np.abs(D[m]) < vs)).sum())
        row += f'{100 * obs / n_tot:5.0f}%({100 * occ / n_tot:3.0f}) '
    print(row)
