import sys, glob, os, csv, numpy as np
sys.path.insert(0, 'marslab_exploration/nodes'); from ground_tangent import fit_surface, surface_slope
rocks = np.load('main_crater_rocks.npy')
sup = {int(r['TIMESTAMP']): r for r in csv.DictReader(open('gsat_eval/supervision.csv'))}; ts = np.array(sorted(sup))
def qR(x, y, z, w): return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)], [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)], [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])
res = []
for f in sorted(glob.glob('gsat_eval/lidar/*.bin')):
    t = int(os.path.basename(f)[:-4]); k = ts[np.argmin(abs(ts - t))]
    if abs(k - t) > 2e8: continue
    s = sup[k]; R = qR(*[float(s[f'robot_ori_{a}']) for a in 'xyzw']); pos = np.array([float(s[f'robot_posi_{a}']) for a in 'xyz'])
    roll, pitch = np.arctan2(R[2, 1], R[2, 2]), np.arcsin(-R[2, 0]); cr, sr, cp, sp = np.cos(roll), np.sin(roll), np.cos(pitch), np.sin(pitch)
    p = np.fromfile(f, np.float32).reshape(-1, 4)[:, :3].astype(float); p = p[np.hypot(p[:, 0], p[:, 1]) > 2.5] @ np.array([[cp, sp*sr, sp*cr], [0, cr, -sr], [-sp, cp*sr, cp*cr]]).T
    p = p[(abs(p[:, 0]) <= 12) & (abs(p[:, 1]) <= 12) & (abs(p[:, 2]) <= 2)]
    c = fit_surface(p)
    if c is None: continue
    sl = surface_slope(c, p[:, 0], p[:, 1]); nr = np.sum((np.hypot(rocks[:, 0] - pos[0], rocks[:, 1] - pos[1]) < 10) & (rocks[:, 5] >= 0.5))
    res.append((np.percentile(sl, 90), sl.max(), nr, f))
res.sort(reverse=True)
for r in res[:8]: print('%.1f %.1f %d %s' % r)
print('scans with max fitted slope > 25:', sum(r[1] > 25 for r in res), 'of', len(res))
