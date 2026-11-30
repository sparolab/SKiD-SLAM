# How the ground surface is fitted: plane + sine/cosine terms (L = 24 m) on a real scan slice, robust re-weighting
# of rock cells, then height above the surface (h) and slope.
import sys, os, csv, numpy as np, matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
sys.path.insert(0, 'marslab_exploration/nodes'); from ground_tangent import fit_surface, to_tangent, basis, L
F = 'gsat_eval/lidar/376216686287.bin'
sup = {int(r['TIMESTAMP']): r for r in csv.DictReader(open('gsat_eval/supervision.csv'))}; ts = np.array(sorted(sup))
s = sup[ts[np.argmin(abs(ts - int(os.path.basename(F)[:-4])))]]
def qR(x, y, z, w): return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)], [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)], [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])
R = qR(*[float(s[f'robot_ori_{a}']) for a in 'xyzw']); pos = np.array([float(s[f'robot_posi_{a}']) for a in 'xyz'])
roll, pitch, yaw = np.arctan2(R[2, 1], R[2, 2]), np.arcsin(-R[2, 0]), np.arctan2(R[1, 0], R[0, 0]); cr, sr, cp, sp = np.cos(roll), np.sin(roll), np.cos(pitch), np.sin(pitch)
p = np.fromfile(F, np.float32).reshape(-1, 4)[:, :3].astype(float); p = p[np.hypot(p[:, 0], p[:, 1]) > 2.5] @ np.array([[cp, sp*sr, sp*cr], [0, cr, -sr], [-sp, cp*sr, cp*cr]]).T
p = p[(abs(p[:, 0]) <= 12) & (abs(p[:, 1]) <= 12) & (abs(p[:, 2]) <= 2)]
c = fit_surface(p); tg = to_tangent(p, c)
rocks = np.load('main_crater_rocks.npy'); dx, dy = rocks[:, 0] - pos[0], rocks[:, 1] - pos[1]
rb = np.c_[np.cos(yaw) * dx + np.sin(yaw) * dy, -np.sin(yaw) * dx + np.cos(yaw) * dy, rocks[:, 3:6]]
rb = rb[(np.hypot(rb[:, 0], rb[:, 1]) < 12) & (rb[:, 4] >= 0.5)]
cnt = [np.sum(np.hypot(p[:, 0] - r[0], p[:, 1] - r[1]) < max(r[2], r[3]) / 2 + 0.3) for r in rb]; rk = rb[int(np.argmax(cnt))]
# slice: through the rock, along the direction from the rover to it
d = rk[:2] / np.linalg.norm(rk[:2]); nrm = np.array([-d[1], d[0]])
along, across = p[:, :2] @ d, p[:, :2] @ nrm - rk[:2] @ nrm; m = abs(across) < 0.5
onr = np.hypot(p[:, 0] - rk[0], p[:, 1] - rk[1]) < max(rk[2], rk[3]) / 2 + 0.3
t = np.linspace(along[m].min() - 0.5, along[m].max() + 0.5, 300); X, Y = t * d[0] + (rk[:2] @ nrm) * nrm[0], t * d[1] + (rk[:2] @ nrm) * nrm[1]
B = basis(X, Y)   # columns: 1, x, y, then for k = 1, 2 and u in (x, y, x+y, x-y): sin, cos
plane = B[:, :3] @ c[:3]; k1 = B[:, 3:11] @ c[3:11]; k2 = B[:, 11:19] @ c[11:19]; surf = plane + k1 + k2
fig, axs = plt.subplots(2, 2, figsize=(15, 9.2), dpi=115)
ax = axs[0, 0]
ax.scatter(along[m & ~onr], p[m & ~onr, 2], s=5, c='#666', label='ground points'); ax.scatter(along[m & onr], p[m & onr, 2], s=7, c='C3', label='rock points')
ax.set_title('1. LiDAR points on a slice through a rock (levelled sensor frame)'); ax.set_xlabel('distance from the rover [m]'); ax.set_ylabel('z [m]'); ax.legend()
ax = axs[0, 1]
ax.plot(t, plane - plane.mean(), 'C0', lw=2, label='plane  a0 + a1 x + a2 y')
ax.plot(t, k1, 'C2', lw=2, label='k = 1 terms  (period 24 m)'); ax.plot(t, k2, 'C4', lw=2, label='k = 2 terms  (period 12 m)')
ax.axhline(0, color='#bbb', lw=0.8)
ax.set_title('2. The surface is a sum of a plane and sine / cosine waves\n(their values along this slice, plane shifted to mean 0)'); ax.set_xlabel('distance from the rover [m]'); ax.set_ylabel('contribution [m]'); ax.legend(fontsize=9)
ax = axs[1, 0]
ax.scatter(along[m & ~onr], p[m & ~onr, 2], s=5, c='#666'); ax.scatter(along[m & onr], p[m & onr, 2], s=7, c='C3')
ax.plot(t, surf, 'C1', lw=2.5, label='fitted surface s = plane + waves')
ax.set_title('3. Least-squares fit to the 10th-percentile height of 1 m cells;\ncells > 0.15 m above the fit get weight 0.05 (4 passes) -> rocks ignored'); ax.set_xlabel('distance from the rover [m]'); ax.set_ylabel('z [m]'); ax.legend()
ax = axs[1, 1]
ax.scatter(along[m & ~onr], tg[m & ~onr, 2], s=5, c='#666'); ax.scatter(along[m & onr], tg[m & onr, 2], s=7, c='C3'); ax.axhline(0, color='C1', lw=2.5)
ax2 = ax.twinx(); ax2.plot(t, np.degrees(np.arctan(np.hypot(*np.gradient(surf, t)[None]))) if False else np.degrees(np.arctan(abs(np.gradient(surf, t)))), 'C0--', lw=1.5); ax2.set_ylabel('slope along the slice [deg] (dashed)', color='C0'); ax2.set_ylim(0, 40)
ax.set_title('4. GSAT input: h = (z - s) / sqrt(1 + |grad s|^2)  (height along the normal)\nand slope = atan |grad s| / 30 deg as a 4th channel; > 25 deg -> blocked'); ax.set_xlabel('distance from the rover [m]'); ax.set_ylabel('h [m]')
fig.text(0.5, 0.005, 's(x, y) = a0 + a1 x + a2 y + sum_{k=1,2} sum_{u in {x, y, x+y, x-y}} [ b_ku sin(2 pi k u / 24) + c_ku cos(2 pi k u / 24) ]     (19 coefficients, fitted per scan over the 24 x 24 m window)', ha='center', fontsize=11, family='monospace')
plt.tight_layout(rect=(0, 0.03, 1, 1)); plt.savefig('viz/gsat_how.png'); print('rock', rk, 'slope median', np.median(tg[:, 3] * 30))
