# Before/after figure for GSAT's input: one recorded scan on a ~20 deg slope with rocks.
import sys, os, csv, types, numpy as np, torch, matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap
for m in ['rclpy', 'rclpy.node', 'rclpy.qos', 'grid_map_msgs', 'grid_map_msgs.msg', 'nav_msgs', 'nav_msgs.msg', 'sensor_msgs', 'sensor_msgs.msg', 'std_msgs', 'std_msgs.msg']:
    sys.modules[m] = types.SimpleNamespace(Node=object, qos_profile_sensor_data=None, GridMap=None, Odometry=None, PointCloud2=None, Float32MultiArray=None)
sys.path.insert(0, 'marslab_exploration/nodes'); import gsat_travel as gt
from ground_tangent import fit_surface, to_tangent, surface_slope, basis
F = sys.argv[1] if len(sys.argv) > 1 else 'gsat_eval/lidar/376216686287.bin'
sup = {int(r['TIMESTAMP']): r for r in csv.DictReader(open('gsat_eval/supervision.csv'))}; ts = np.array(sorted(sup))
t = int(os.path.basename(F)[:-4]); s = sup[ts[np.argmin(abs(ts - t))]]
R = gt.quat_to_R([float(s[f'robot_ori_{a}']) for a in 'xyzw']); pos = np.array([float(s[f'robot_posi_{a}']) for a in 'xyz'])
roll, pitch, yaw = gt.roll_pitch_yaw(R); cr, sr, cp, sp = np.cos(roll), np.sin(roll), np.cos(pitch), np.sin(pitch)
p = np.fromfile(F, np.float32).reshape(-1, 4)[:, :3].astype(float); p = p[np.hypot(p[:, 0], p[:, 1]) > 2.5] @ np.array([[cp, sp*sr, sp*cr], [0, cr, -sr], [-sp, cp*sr, cp*cr]]).T
p = p[(abs(p[:, 0]) <= 12) & (abs(p[:, 1]) <= 12) & (abs(p[:, 2]) <= 2)]
c = fit_surface(p); tg = to_tangent(p, c)
rocks = np.load('main_crater_rocks.npy')
def body(x, y): dx, dy = x - pos[0], y - pos[1]; return np.cos(yaw) * dx + np.sin(yaw) * dy, -np.sin(yaw) * dx + np.cos(yaw) * dy
rk = [(*body(r[0], r[1]), r[3], r[4], r[5]) for r in rocks if np.hypot(*body(r[0], r[1])) < 14 and r[5] >= 0.3]
# strip through the biggest rock along the steepest direction
pw = p[:, :2]
big = max(rk, key=lambda r: np.sum((abs(pw[:, 0] - r[0]) < r[2] / 2 + 0.5) & (abs(pw[:, 1] - r[1]) < r[3] / 2 + 0.5))); gx = (basis(np.array([big[0] + 1e-3]), np.array([big[1]])) @ c - basis(np.array([big[0]]), np.array([big[1]])) @ c)[0] / 1e-3
gy = (basis(np.array([big[0]]), np.array([big[1] + 1e-3])) @ c - basis(np.array([big[0]]), np.array([big[1]])) @ c)[0] / 1e-3
d = np.array([gx, gy]); d /= np.linalg.norm(d); nrm = np.array([-d[1], d[0]])
rel = p[:, :2] - np.array(big[:2]); along, across = rel @ d, rel @ nrm; m = (abs(across) < 0.6) & (abs(along) < 9)
fig = plt.figure(figsize=(16, 9.6), dpi=110)
ax = fig.add_subplot(2, 3, 1)
onr = m & (np.hypot(*rel.T) < max(big[2], big[3]) / 2 + 0.2)
ax.scatter(along[m], p[m, 2], s=4, c=np.where(onr[m], 'C3', '#555')); L = np.linspace(along[m].min(), along[m].max(), 200)
xy = np.array(big[:2])[None] + L[:, None] * d[None]; ax.plot(L, basis(xy[:, 0], xy[:, 1]) @ c, 'C1', lw=2, label='fitted ground surface')
ax.set_title('(a) Before: raw height z (sensor frame)\nslice through the rock along the slope'); ax.set_xlabel('distance along the slope [m]'); ax.set_ylabel('z [m]'); ax.legend(loc='upper left')
ax.text(0.02, 0.02, f'red: points on the {big[4]:.1f} m rock', transform=ax.transAxes, color='C3')
ax.axhspan(-9, 9, color='none')
ax = fig.add_subplot(2, 3, 2)
ax.scatter(along[m], tg[m, 2], s=4, c=np.where(onr[m], 'C3', '#555')); ax.axhline(0, color='C1', lw=2)
ax.set_title('(b) After: height above the fitted ground\n(offset along the surface normal)'); ax.set_xlabel('distance along the slope [m]'); ax.set_ylabel('h [m]')
ax = fig.add_subplot(2, 3, 3)
sl = np.degrees(np.arctan(tg[:, 3] * 0 + 1)) if False else tg[:, 3] * 30
sc = ax.scatter(p[:, 0], p[:, 1], c=sl, s=1, cmap='viridis', vmin=0, vmax=30); plt.colorbar(sc, ax=ax, label='ground slope [deg]')
st = sl > 25; ax.scatter(p[st, 0], p[st, 1], s=2, c='r')
ax.set_title(f'(c) Added 4th channel: fitted ground slope at each point\n(red: > 25 deg, blocked by the rule; here max {sl.max():.0f} deg)'); ax.set_aspect('equal'); ax.set_xlim(-12, 12); ax.set_ylim(-12, 12)
for r in rk: ax.add_patch(plt.Circle(r[:2], max(r[2], r[3]) / 2, fill=False, color='w', lw=1.2))
# GSAT costs
def model(ck, mode, lim):
    n = object.__new__(gt.GsatTravel); n.range = [-12.0, -12.0, -2.0, 12.0, 12.0, 2.0]; n.vox = [0.15, 0.15, 4.0]; n.filter_range = 2.5; n.min_points = 3
    n.input, n.slope_limit, n.slope_cost, n.cost_at_radius = mode, lim, 1.0, 0.4; k = torch.load(ck, map_location='cpu')
    n.geo = gt.geo_feature(voxel_size=n.vox, point_cloud_range=n.range, point_feature=mode == 'tangent_slope'); n.geo.load_state_dict(k['feature_model']); n.geo.eval()
    n.head = gt.gsat_head(); n.head.load_state_dict(k['head_model']); n.head.eval(); n.center = k['center_c'].reshape(1, -1).float(); r = k['mean_radius_val']; n.radius = float(r.item() if hasattr(r, 'item') else r); return n
P0 = np.fromfile(F, np.float32).reshape(-1, 4)[:, :3].astype(float)
cmap = matplotlib.colormaps['RdYlGn_r']
for i, (title, ck, mode, lim) in enumerate([('(d) Original GSAT (raw z input)', 'gsat_data/marslab_main_crater/checkpoint/best_model_33.pth', 'raw', 0),
                                            ('(e) Ours: tangent + slope (e29) + 25 deg rule', 'gsat_data/marslab_main_crater_tangent_slope/checkpoint/best_model_29.pth', 'tangent_slope', 25)]):
    n = model(ck, mode, lim); dist, slope = n.gsat_bev(P0, R); cost = 0.4 * dist / n.radius
    if lim: cost = np.where(slope > lim, np.maximum(cost, 1.0), cost)
    ax = fig.add_subplot(2, 3, 4 + i); im = ax.imshow(np.clip(cost, 0, 0.8), origin='lower', extent=[-12, 12, -12, 12], cmap=cmap, vmin=0, vmax=0.8, interpolation='nearest')
    ax.contour(np.linspace(-12, 12, 160), np.linspace(-12, 12, 160), np.nan_to_num(cost, nan=0), levels=[0.4], colors='k', linewidths=0.8)
    for r in rk: ax.add_patch(plt.Circle(r[:2], max(r[2], r[3]) / 2, fill=False, color='b', lw=1.5))
    seen = np.isfinite(cost); blocked = cost >= 0.4
    ax.set_title(f'{title}\nblocked cells {100*blocked[seen].mean():.1f}% of seen'); ax.set_aspect('equal'); ax.set_facecolor('#ddd')
plt.colorbar(im, ax=fig.axes[-1], label='travel cost (CUTE blocks >= 0.4)')
ax = fig.add_subplot(2, 3, 6); ax.axis('off')
ax.text(0, 1, 'What changed\n\n1. Ground surface per scan: plane + sin/cos\n   (k = 1, 2; 24 m period) fitted to the 10th-pct\n   height of 1 m cells, rocks down-weighted.\n2. z -> height above that surface along its\n   normal (a, b): slope removed, rocks stand out.\n3. 4th point channel = surface slope / 30 deg (c);\n   GSAT pillar input 7 -> 8 channels.\n4. Retrained on the same data (best val e29).\n5. Node rule: surface slope > 25 deg -> blocked\n   (GSAT never learns slope: rovers drove slopes).\n\nblue circles: GT rocks >= 0.3 m', va='top', family='monospace', fontsize=10.5)
fig.suptitle(f'GSAT input: raw height vs ground-tangent height + slope (Main Crater scan, ground slope median {np.median(sl):.0f} deg)', fontsize=14)
plt.tight_layout(); plt.savefig('viz/gsat_tangent_explained.png'); print('ok')
