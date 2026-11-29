# Original GSAT (raw, e33) vs ours (ground-tangent + slope feature, e29, slope rule 25 deg) on the recorded GSAT
# evaluation scans: nodes/gsat_travel.py's gsat_bev, cost per 0.15 m cell (CUTE blocks cost >= 0.4), GT rocks
# (>= 0.3 m) outlined.   gsat_compare.py OUT_DIR
import sys, os, glob, csv, types, numpy as np, torch, cv2
for m in ['rclpy', 'rclpy.node', 'rclpy.qos', 'grid_map_msgs', 'grid_map_msgs.msg', 'nav_msgs', 'nav_msgs.msg', 'sensor_msgs', 'sensor_msgs.msg', 'std_msgs', 'std_msgs.msg']:
    sys.modules[m] = types.SimpleNamespace(Node=object, qos_profile_sensor_data=None, GridMap=None, Odometry=None, PointCloud2=None, Float32MultiArray=None)
sys.path.insert(0, 'marslab_exploration/nodes'); import gsat_travel as gt
out = sys.argv[1]; os.makedirs(out, exist_ok=True); torch.set_num_threads(8)
def model(ck_path, mode, lim):
    n = object.__new__(gt.GsatTravel)
    n.range = [-12.0, -12.0, -2.0, 12.0, 12.0, 2.0]; n.vox = [0.15, 0.15, 4.0]; n.filter_range = 2.5; n.min_points = 3
    n.input, n.slope_limit, n.slope_cost, n.cost_at_radius = mode, lim, 1.0, 0.4
    ck = torch.load(ck_path, map_location='cpu')
    n.geo = gt.geo_feature(voxel_size=n.vox, point_cloud_range=n.range, point_feature=mode == 'tangent_slope'); n.geo.load_state_dict(ck['feature_model']); n.geo.eval()
    n.head = gt.gsat_head(); n.head.load_state_dict(ck['head_model']); n.head.eval()
    n.center = ck['center_c'].reshape(1, -1).float(); r = ck['mean_radius_val']; n.radius = float(r.item() if hasattr(r, 'item') else r)
    return n
M = [('Original GSAT (raw input)', model('gsat_data/marslab_main_crater/checkpoint/best_model_33.pth', 'raw', 0)),
     ('Ours (ground tangent + slope, 25 deg rule)', model('gsat_data/marslab_main_crater_tangent_slope/checkpoint/best_model_29.pth', 'tangent_slope', 25))]
rocks = np.load('main_crater_rocks.npy')
sup = {int(r['TIMESTAMP']): r for r in csv.DictReader(open('gsat_eval/supervision.csv'))}; ts = np.array(sorted(sup))
def color(cost):
    c = np.clip(cost / 0.8, 0, 1); img = np.zeros(cost.shape + (3,), np.uint8)
    img[..., 2] = (255 * np.clip(2 * c, 0, 1)).astype(np.uint8); img[..., 1] = (255 * np.clip(2 - 2 * c, 0, 1)).astype(np.uint8); img[..., 0] = 40
    img[cost >= 0.4] = (40, 30, 230); img[~np.isfinite(cost)] = (35, 35, 35); return img
# accumulate each model's cost in a world grid (latest value per cell, as the node's memory does)
items = []
for f in sorted(glob.glob('gsat_eval/lidar/*.bin')):
    t = int(os.path.basename(f)[:-4]); kk = ts[np.argmin(abs(ts - t))]
    if abs(kk - t) > 2e8: continue
    s_ = sup[kk]; items.append((f, gt.quat_to_R([float(s_[f'robot_ori_{a}']) for a in 'xyzw']), np.array([float(s_[f'robot_posi_{a}']) for a in 'xyz'])))
P = np.array([it[2][:2] for it in items]); lo = P.min(0) - 13; hi = P.max(0) + 13; RES = 0.15
NX, NY = int((hi[0] - lo[0]) / RES), int((hi[1] - lo[1]) / RES)
acc = [np.full((NY, NX), np.nan, np.float32) for _ in M]
gx, gy = np.meshgrid(-12 + (np.arange(160) + 0.5) * 0.15, -12 + (np.arange(160) + 0.5) * 0.15)
rk = rocks[(rocks[:, 0] > lo[0]) & (rocks[:, 0] < hi[0]) & (rocks[:, 1] > lo[1]) & (rocks[:, 1] < hi[1]) & (rocks[:, 5] >= 0.3)]
SC = 2
def to_px(x, y): return int((x - lo[0]) / RES * SC), int((NY - (y - lo[1]) / RES) * SC)
k = 0
for i, (f, R, pos) in enumerate(items):
    _, _, yaw = gt.roll_pitch_yaw(R)
    p = np.fromfile(f, np.float32).reshape(-1, 4)[:, :3].astype(np.float64)
    wx = pos[0] + np.cos(yaw) * gx - np.sin(yaw) * gy; wy = pos[1] + np.sin(yaw) * gx + np.cos(yaw) * gy
    ix, iy = ((wx - lo[0]) / RES).astype(int), ((wy - lo[1]) / RES).astype(int)
    panels = []
    for (name, n), A in zip(M, acc):
        bev = n.gsat_bev(p, R)
        if bev is not None:
            dist, slope = bev; cost = n.cost_at_radius * dist / n.radius
            if n.slope_limit > 0: cost = np.where(slope > n.slope_limit, np.maximum(cost, 1.0), cost)
            ok = np.isfinite(cost) & (ix >= 0) & (ix < NX) & (iy >= 0) & (iy < NY)
            A[iy[ok], ix[ok]] = cost[ok]
        img = cv2.resize(color(A)[::-1], None, fx=SC, fy=SC, interpolation=cv2.INTER_NEAREST)
        for x, y, z, sx, sy, sz in rk:
            u, v = to_px(x, y); cv2.ellipse(img, (u, v), (max(2, int(sx / 2 / RES * SC)), max(2, int(sy / 2 / RES * SC))), 0, 0, 360, (255, 255, 255), 1, cv2.LINE_AA)
        tw = np.array([it[2][:2] for it in items[:i + 1]]); tr = np.array([to_px(*q) for q in tw], np.int32)
        cut = np.where(np.hypot(*np.diff(tw, axis=0).T) > 3.0)[0] + 1   # separate recordings: no connecting line
        cv2.polylines(img, [seg for seg in np.split(tr, cut) if len(seg) > 1], False, (255, 200, 0), 2, cv2.LINE_AA)
        cv2.circle(img, tuple(tr[-1]), 6, (255, 200, 0), -1, cv2.LINE_AA)
        bar = np.zeros((44, img.shape[1], 3), np.uint8); cv2.putText(bar, name, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.75, (255, 255, 255), 1, cv2.LINE_AA)
        panels.append(np.vstack([bar, img]))
    gap = np.zeros((panels[0].shape[0], 8, 3), np.uint8); fr = np.hstack([panels[0], gap, panels[1]])
    leg = np.zeros((40, fr.shape[1], 3), np.uint8)
    cv2.putText(leg, 'green: free  -> red: higher cost   red-blue fill: blocked (cost >= 0.4)   white: GT rocks >= 0.3 m   cyan: rover path', (10, 27), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (220, 220, 220), 1, cv2.LINE_AA)
    fr = np.vstack([fr, leg]); fr = fr[:fr.shape[0] // 2 * 2, :fr.shape[1] // 2 * 2]
    cv2.imwrite(f'{out}/{k:05d}.jpg', fr, [cv2.IMWRITE_JPEG_QUALITY, 92]); k += 1
np.savez(f'{out}/acc.npz', raw=acc[0], ours=acc[1], lo=lo, res=RES)
print(k, 'frames', fr.shape)
