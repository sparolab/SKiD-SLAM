import sys, glob, os, csv, numpy as np
sys.path.insert(0, 'marslab_exploration/nodes'); from ground_tangent import fit_surface, surface_slope
rocks = np.load('main_crater_rocks.npy'); rocks = rocks[rocks[:, 5] >= 0.5]
sup = {int(r['TIMESTAMP']): r for r in csv.DictReader(open('gsat_eval/supervision.csv'))}; ts = np.array(sorted(sup))
def qR(x, y, z, w): return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)], [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)], [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])
res = []
for f in sorted(glob.glob('gsat_eval/lidar/*.bin')):
    t = int(os.path.basename(f)[:-4]); k = ts[np.argmin(abs(ts - t))]
    if abs(k - t) > 2e8: continue
    s = sup[k]; R = qR(*[float(s[f'robot_ori_{a}']) for a in 'xyzw']); pos = np.array([float(s[f'robot_posi_{a}']) for a in 'xyz'])
    roll, pitch, yaw = np.arctan2(R[2, 1], R[2, 2]), np.arcsin(-R[2, 0]), np.arctan2(R[1, 0], R[0, 0]); cr, sr, cp, sp = np.cos(roll), np.sin(roll), np.cos(pitch), np.sin(pitch)
    p = np.fromfile(f, np.float32).reshape(-1, 4)[:, :3].astype(float); p = p[np.hypot(p[:, 0], p[:, 1]) > 2.5] @ np.array([[cp, sp*sr, sp*cr], [0, cr, -sr], [-sp, cp*sr, cp*cr]]).T
    p = p[(abs(p[:, 0]) <= 12) & (abs(p[:, 1]) <= 12) & (abs(p[:, 2]) <= 2)]
    c = fit_surface(p)
    if c is None: continue
    wx = pos[0] + np.cos(yaw) * p[:, 0] - np.sin(yaw) * p[:, 1]; wy = pos[1] + np.sin(yaw) * p[:, 0] + np.cos(yaw) * p[:, 1]
    best = (0, None)
    for r in rocks[(abs(rocks[:, 0] - pos[0]) < 14) & (abs(rocks[:, 1] - pos[1]) < 14)]:
        n = np.sum((abs(wx - r[0]) < r[3] / 2) & (abs(wy - r[1]) < r[4] / 2))
        if n > best[0]: best = (n, r)
    if best[1] is None: continue
    sl = np.median(surface_slope(c, p[:, 0], p[:, 1]))
    res.append((best[0] * (sl > 10), best[0], sl, f, best[1][5]))
res.sort(key=lambda r: -r[0])
for r in res[:6]: print('%d pts on rock, median slope %.1f, %s, rock h %.1f' % (r[1], r[2], r[3], r[4]))
