#!/usr/bin/env python3
"""SKiD-SLAM fused keyframes vs ground truth, any environment.

  python3 eval_fused.py SKID_DIR GT0.txt GT1.txt ... [--lever x,y,z] [--png out.png]

SKID_DIR: SKiD-SLAM's saved poses (robot0_keyframes.txt; robot<i>_keyframes_map.txt = robot i's keyframes in the
fused frame, i.e. robot0's odometry frame). GT<i>.txt: ground truth of robot i (TUM: t x y z qx qy qz qw, any world
frame shared by all robots, same clock). --lever: the estimator body (FAST-LIO's IMU) in the GT body frame, so GT
is moved onto the point the keyframes describe (default 0). GT is brought into the frame of robot0's keyframes (x, y,
yaw) with robot0's first keyframe and the GT at its stamp (known start, no fit): a robot may turn or slip while it
waits, so GT from another moment would turn all the errors. Also fits each robot's own keyframes to GT (2-D rigid) to separate odometry
error from the error of the fused transform."""
import argparse
import numpy as np

ap = argparse.ArgumentParser()
ap.add_argument('skid')
ap.add_argument('gt', nargs='+')
ap.add_argument('--lever', default='0,0,0')
ap.add_argument('--png')
a = ap.parse_args()
lever = np.array([float(v) for v in a.lever.split(',')])


def yaw_of(q):
    qx, qy, qz, qw = q.T
    return np.arctan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))


def fit(A, B):
    ca, cb = A.mean(0), B.mean(0)
    U, _, Vt = np.linalg.svd((A - ca).T @ (B - cb))
    R = Vt.T @ U.T
    if np.linalg.det(R) < 0:
        Vt[1] *= -1
        R = Vt.T @ U.T
    return R, cb - R @ ca


def gt_points(path):
    g = np.loadtxt(path, ndmin=2)
    yaw = yaw_of(g[:, 4:8])
    c, s = np.cos(yaw), np.sin(yaw)
    xy = g[:, 1:3] + np.c_[c * lever[0] - s * lever[1], s * lever[0] + c * lever[1]]
    return g[:, 0], xy, yaw


gts = [gt_points(p) for p in a.gt]
k0 = np.loadtxt(f'{a.skid}/robot0_keyframes.txt', ndmin=2)
k0 = k0[(k0[:, 0] >= gts[0][0][0]) & (k0[:, 0] <= gts[0][0][-1])][0]
t0 = k0[0]
xy0 = np.array([np.interp(t0, gts[0][0], gts[0][1][:, i]) for i in (0, 1)])
yaw0 = np.interp(t0, gts[0][0], np.unwrap(gts[0][2])) - yaw_of(k0[None, 4:8])[0]
R0 = np.array([[np.cos(yaw0), np.sin(yaw0)], [-np.sin(yaw0), np.cos(yaw0)]])   # world -> robot0's keyframe frame
curves = []
for i, (t, xy, _) in enumerate(gts):
    g = (xy - xy0) @ R0.T + k0[1:3]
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
    gi = np.c_[np.interp(fused[m, 0], t, g[:, 0]), np.interp(fused[m, 0], t, g[:, 1])]
    e = np.linalg.norm(fused[m, 1:3] - gi, axis=1)
    mo = (own[:, 0] >= t[0]) & (own[:, 0] <= t[-1])
    go = np.c_[np.interp(own[mo, 0], t, g[:, 0]), np.interp(own[mo, 0], t, g[:, 1])]
    R, tt = fit(own[mo, 1:3], go)
    eo = np.linalg.norm(own[mo, 1:3] @ R.T + tt - go, axis=1)
    print(f'robot{i}: {m.sum()} keyframes | fused vs GT RMSE {np.sqrt((e ** 2).mean()):.2f} m, max {e.max():.2f} m'
          f' | own odometry after a best 2-D fit RMSE {np.sqrt((eo ** 2).mean()):.2f} m')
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
