#!/usr/bin/env python3
"""SKiD-SLAM fused keyframes vs ground truth, any environment.

  python3 eval_fused.py SKID_DIR GT0.txt GT1.txt ... [--lever x,y,z] [--png out.png]

SKID_DIR: SKiD-SLAM's saved poses (robot0_keyframes.txt; robot<i>_keyframes_map.txt = robot i's keyframes in the
fused frame, i.e. robot0's odometry frame). GT<i>.txt: ground truth of robot i (TUM: t x y z qx qy qz qw, any world
frame shared by all robots, same clock). --lever: the estimator body (FAST-LIO's IMU) in the GT body frame, so GT
is moved onto the point the keyframes describe (default 0). GT is brought into the frame of robot0's keyframes with the full
pose (3-D) of robot0's first keyframe and the GT at its stamp (known start, no fit): a robot may turn or slip while it
waits, so GT from another moment would turn all the errors. Until 2026-12-26 only x, y and yaw were aligned; the odometry frame is
tilted like the robot at the start, and 7 deg on a crater slope gave 0.2-0.35 m of error that was not there. Errors are horizontal
distances. Also fits each robot's own keyframes to GT (3-D rigid) to separate odometry error from the error of the fused transform."""
import argparse
import numpy as np

ap = argparse.ArgumentParser()
ap.add_argument('skid')
ap.add_argument('gt', nargs='+')
ap.add_argument('--lever', default='0,0,0')
ap.add_argument('--png')
a = ap.parse_args()
lever = np.array([float(v) for v in a.lever.split(',')])


def rot(q):
    x, y, z, w = np.asarray(q) / np.linalg.norm(q)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def fit(A, B):
    ca, cb = A.mean(0), B.mean(0)
    U, _, Vt = np.linalg.svd((A - ca).T @ (B - cb))
    R = Vt.T @ np.diag([1, 1, np.linalg.det(Vt.T @ U.T)]) @ U.T
    return R, cb - R @ ca


def gt_points(path):
    g = np.loadtxt(path, ndmin=2)
    return g[:, 0], g[:, 1:4] + np.array([rot(q) @ lever for q in g[:, 4:8]]), g[:, 4:8]


gts = [gt_points(p) for p in a.gt]
k0 = np.loadtxt(f'{a.skid}/robot0_keyframes.txt', ndmin=2)
k0 = k0[(k0[:, 0] >= gts[0][0][0]) & (k0[:, 0] <= gts[0][0][-1])][0]
t0 = k0[0]
at = lambda t, p, s: np.array([np.interp(s, t, p[:, i]) for i in range(3)]).T
R0 = rot(k0[4:8]) @ rot(gts[0][2][np.argmin(abs(gts[0][0] - t0))]).T   # world -> robot0's keyframe frame
p0 = at(gts[0][0], gts[0][1], t0)
curves = []
for i, (t, xyz, _) in enumerate(gts):
    g = (xyz - p0) @ R0.T + k0[1:4]
    try:
        own = np.loadtxt(f'{a.skid}/robot{i}_keyframes.txt', ndmin=2)
        fused = own if i == 0 else np.loadtxt(f'{a.skid}/robot{i}_keyframes_map.txt', ndmin=2)
    except OSError:
        print(f'robot{i}: not fused (no keyframes in the fused frame)')
        continue
    m = (fused[:, 0] >= t[0]) & (fused[:, 0] <= t[-1])
    if not m.any():
        print(f'robot{i}: no keyframes within the ground truth time range')
        continue
    up = R0 @ [0, 0, 1]   # horizontal distance: the frame itself may be tilted
    flat = lambda d: np.linalg.norm(d - np.outer(d @ up, up), axis=1)
    e = flat(fused[m, 1:4] - at(t, g, fused[m, 0]))
    mo = (own[:, 0] >= t[0]) & (own[:, 0] <= t[-1])
    go = at(t, g, own[mo, 0])
    R, tt = fit(own[mo, 1:4], go)
    eo = flat(own[mo, 1:4] @ R.T + tt - go)
    print(f'robot{i}: {m.sum()} keyframes | fused vs GT RMSE {np.sqrt((e ** 2).mean()):.2f} m, max {e.max():.2f} m'
          f' | own odometry after a best 3-D fit RMSE {np.sqrt((eo ** 2).mean()):.2f} m')
    curves.append((i, g, fused, m, e))

if a.png and curves:
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    C = ['#2a78d6', '#eb6834', '#1baf7a', '#9b59b6']
    fig, (p, q) = plt.subplots(1, 2, figsize=(13, 6), gridspec_kw={'width_ratios': [1.25, 1]})
    for k, (i, g, fused, m, e) in enumerate(curves):
        p.plot(g[:, 0], g[:, 1], '-', color=C[k % 4], lw=2, alpha=0.35)
        p.plot(fused[:, 1], fused[:, 2], 'o', ms=4, color=C[k % 4], mec='white', mew=0.8, label=f'robot{i}')
        q.plot(fused[m, 0] - fused[m, 0][0], e, '-', color=C[k % 4], lw=2, label=f'robot{i}')
    p.set_aspect('equal'); p.grid(alpha=0.3); p.legend(frameon=False)
    p.set_title('SKiD-SLAM fused keyframes (dots) vs GT (lines)', loc='left')
    p.set_xlabel('x [m]'); p.set_ylabel('y [m]')
    q.grid(alpha=0.3); q.legend(frameon=False); q.set_ylim(bottom=0)
    q.set_title('Fused keyframe error', loc='left'); q.set_xlabel('time since first keyframe [s]'); q.set_ylabel('error [m]')
    fig.tight_layout(); fig.savefig(a.png, dpi=130)
