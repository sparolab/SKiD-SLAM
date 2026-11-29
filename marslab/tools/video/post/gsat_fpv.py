# First-person view of the showcase scene: the recorded LiDAR scan seen from the rover's mast camera, each point
# coloured by the cost of its cell in the accumulated travel map of each model (original vs ours).
import sys, glob, os, csv, numpy as np, cv2
sys.path.insert(0, 'marslab_exploration/nodes')
d = np.load('viz/gsat_cmp/acc.npz'); lo, res = d['lo'], float(d['res']); c = np.load('viz/gsat_best.npy')
rocks = np.load('main_crater_rocks.npy')
near = rocks[(abs(rocks[:, 0] - c[0]) < 9) & (abs(rocks[:, 1] - c[1]) < 9) & (rocks[:, 5] >= 0.3)]
rk = near[np.argmax(near[:, 3] * near[:, 4])]; print('rock', rk)
def Rq(x, y, z, w):
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)], [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)], [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])
sup = {int(r['TIMESTAMP']): r for r in csv.DictReader(open('gsat_eval/supervision.csv'))}; ts = np.array(sorted(sup))
best = None
for f in sorted(glob.glob('gsat_eval/lidar/*.bin')):
    t = int(os.path.basename(f)[:-4]); k = ts[np.argmin(abs(ts - t))]
    if abs(k - t) > 2e8: continue
    s = sup[k]; R = Rq(*[float(s[f'robot_ori_{a}']) for a in 'xyzw']); pos = np.array([float(s[f'robot_posi_{a}']) for a in 'xyz'])
    v = rk[:2] - pos[:2]; dist = np.hypot(*v); fwd = R[:2, 0] / np.linalg.norm(R[:2, 0]); ang = np.degrees(np.arccos(np.clip(v @ fwd / dist, -1, 1)))
    if 4 < dist < 12 and ang < 30:
        score = ang + abs(dist - 7) * 3
        if best is None or score < best[0]: best = (score, f, R, pos, dist, ang)
_, f, R, pos, dist, ang = best; print('scan', f, 'dist %.1f m, bearing %.0f deg' % (dist, ang))
# LiDAR points in the world from every scan within 15 m of the rock (sensor at its GT pose), for density
ws = []
for g in sorted(glob.glob('gsat_eval/lidar/*.bin')):
    t = int(os.path.basename(g)[:-4]); k = ts[np.argmin(abs(ts - t))]
    if abs(k - t) > 2e8: continue
    s_ = sup[k]; pp = np.array([float(s_[f'robot_posi_{a}']) for a in 'xyz'])
    if np.hypot(*(pp[:2] - rk[:2])) > 15: continue
    Rg = Rq(*[float(s_[f'robot_ori_{a}']) for a in 'xyzw']); q_ = np.fromfile(g, np.float32).reshape(-1, 4)[:, :3].astype(float)
    q_ = q_[np.hypot(q_[:, 0], q_[:, 1]) > 2.5]; ws.append(q_ @ Rg.T + pp)
w = np.concatenate(ws); w = w[np.unique(np.floor(w / 0.08).astype(int), axis=0, return_index=True)[1]]
print(len(ws), 'scans', len(w), 'points')
# camera: rover mast (~2 m above the sensor origin), looking towards the rock, 70 deg hfov
cam = pos + np.array([0, 0, 0.4]) - 1.5 * np.r_[ (rk[:2] - pos[:2]) / dist, 0]
fz = np.r_[rk[:2] - cam[:2], 0.0]; fz /= np.linalg.norm(fz); fz = fz * np.cos(np.radians(12)) + np.array([0, 0, -np.sin(np.radians(12))])
fx = np.cross(fz, [0, 0, 1.0]); fx /= np.linalg.norm(fx); fy = np.cross(fz, fx)
W, H = 960, 600; F = W / 2 / np.tan(np.radians(35))
q = w - cam; z = q @ fz; m = z > 0.5; q, z, wm = q[m], z[m], w[m]
u = (F * (q @ fx) / z + W / 2).astype(int); vv = (F * (q @ fy) / z + H / 2).astype(int)
ok = (u >= 0) & (u < W) & (vv >= 0) & (vv < H); u, vv, z, wm = u[ok], vv[ok], z[ok], wm[ok]
order = np.argsort(-z); u, vv, z, wm = u[order], vv[order], z[order], wm[order]
ix, iy = ((wm[:, 0] - lo[0]) / res).astype(int), ((wm[:, 1] - lo[1]) / res).astype(int)
inb = (ix >= 0) & (ix < d['raw'].shape[1]) & (iy >= 0) & (iy < d['raw'].shape[0])
def col(cost):
    out = np.full((len(cost), 3), 110, np.uint8); fin = np.isfinite(cost); q_ = np.clip(cost[fin] / 0.8, 0, 1)
    out[fin, 2] = (255 * np.clip(2 * q_, 0, 1)).astype(np.uint8); out[fin, 1] = (255 * np.clip(2 - 2 * q_, 0, 1)).astype(np.uint8); out[fin, 0] = 40
    out[fin & (cost >= 0.4)] = (40, 30, 230); return out
panels = []
for key, name in (('raw', 'Original GSAT (raw input)'), ('ours', 'Ours (ground tangent + slope)')):
    cost = np.full(len(u), np.nan); cost[inb] = d[key][iy[inb], ix[inb]]
    img = np.full((H, W, 3), (60, 45, 35), np.uint8); cl = col(cost)
    rad = np.clip((5 / z).astype(int), 1, 3)
    for r_ in (3, 2, 1):
        s = rad == r_
        for a, b, cc in zip(u[s], vv[s], cl[s]): cv2.circle(img, (a, b), r_, tuple(int(x) for x in cc), -1)
    bar = np.zeros((44, W, 3), np.uint8); cv2.putText(bar, name, (12, 31), cv2.FONT_HERSHEY_SIMPLEX, 0.85, (255, 255, 255), 2, cv2.LINE_AA)
    panels.append(np.vstack([bar, img]))
fr = np.hstack([panels[0], np.zeros((panels[0].shape[0], 8, 3), np.uint8), panels[1]])
leg = np.zeros((40, fr.shape[1], 3), np.uint8)
cv2.putText(leg, f'rover view, LiDAR points coloured by travel-map cost: green free, red blocked (>= 0.4), grey unseen.  rock {rk[5]:.1f} m high, {dist:.0f} m ahead', (12, 27), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (220, 220, 220), 1, cv2.LINE_AA)
cv2.imwrite('viz/gsat_best_fpv.png', np.vstack([fr, leg])); cv2.imwrite('viz/fpv_check.jpg', cv2.resize(np.vstack([fr, leg]), None, fx=0.45, fy=0.45))
