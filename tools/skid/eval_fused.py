"""SKiD-SLAM fused keyframes vs MarsLab GT.
usage: python3 eval_fused.py runs/skid_TAG runs/kf_TAG.npz [out.png]
robot0 = rover (its keyframes are the global frame), robot<i>_keyframes_map.txt for the others (TUM). GT comes
from tools/skid/kf_recorder.py (MarsLab world), expressed in rover's first recorded pose (x, y, yaw), the frame
robot0's keyframes start in, so scenes whose spawn is not the world origin compare the same way. Also fits each robot's own
keyframes to GT (2-D rigid) to separate odometry error from the fused transform's error."""
import sys
import numpy as np

skid, kfp = sys.argv[1], sys.argv[2]
out = sys.argv[3] if len(sys.argv) > 3 else None
kf = np.load(kfp)
rovers = ['rover', 'rover2', 'rover3']


def fit(A, B):
    ca, cb = A.mean(0), B.mean(0)
    U, _, Vt = np.linalg.svd((A - ca).T @ (B - cb))
    R = Vt.T @ U.T
    if np.linalg.det(R) < 0:
        Vt[1] *= -1
        R = Vt.T @ U.T
    return R, cb - R @ ca


g0 = kf[f'{rovers[0]}_gt'][0]
qx, qy, qz, qw = g0[3:7]
yaw0 = np.arctan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
R0 = np.array([[np.cos(yaw0), np.sin(yaw0)], [-np.sin(yaw0), np.cos(yaw0)]])   # world -> rover start


def gt_xy(r):
    return (kf[f'{r}_gt'][:, :2] - g0[:2]) @ R0.T


curves = []
for i, r in enumerate(rovers):
    if f'{r}_t' not in kf.files or not len(kf[f'{r}_t']):
        continue
    t, g = kf[f'{r}_t'], gt_xy(r)
    try:
        own = np.loadtxt(f'{skid}/robot{i}_keyframes.txt', ndmin=2)
        fused = own if i == 0 else np.loadtxt(f'{skid}/robot{i}_keyframes_map.txt', ndmin=2)
    except OSError as e:
        print(f'{r}: {e}')
        continue
    m = (fused[:, 0] >= t[0]) & (fused[:, 0] <= t[-1])
    gi = np.c_[np.interp(fused[m, 0], t, g[:, 0]), np.interp(fused[m, 0], t, g[:, 1])]
    e = np.linalg.norm(fused[m, 1:3] - gi, axis=1)
    R, tt = fit(own[m, 1:3], gi)
    eo = np.linalg.norm(own[m, 1:3] @ R.T + tt - gi, axis=1)
    print(f'{r} (robot{i}): {m.sum()} keyframes | fused vs GT RMSE {np.sqrt((e ** 2).mean()):.2f} m, max {e.max():.2f} m'
          f' | own odometry after a best 2-D fit RMSE {np.sqrt((eo ** 2).mean()):.2f} m'
          f' (fit {tt.round(2)}, {np.degrees(np.arctan2(R[1, 0], R[0, 0])):.1f} deg)')
    curves.append((r, g, fused, m, e))

if out:
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    C = ['#2a78d6', '#eb6834', '#1baf7a']
    fig, (a, b) = plt.subplots(1, 2, figsize=(13, 6), gridspec_kw={'width_ratios': [1.25, 1]})
    for k, (r, g, fused, m, e) in enumerate(curves):
        a.plot(g[:, 0], g[:, 1], '-', color=C[k], lw=2, alpha=0.35)
        a.plot(fused[:, 1], fused[:, 2], 'o', ms=4, color=C[k], mec='white', mew=0.8, label=r)
        b.plot(fused[m, 0] - fused[m, 0][0], e, '-', color=C[k], lw=2, label=r)
    a.set_aspect('equal'); a.grid(alpha=0.3); a.legend(frameon=False)
    a.set_title('SKiD-SLAM fused keyframes (dots) vs GT (lines)', loc='left')
    a.set_xlabel('x [m]'); a.set_ylabel('y [m]')
    b.grid(alpha=0.3); b.legend(frameon=False); b.set_ylim(bottom=0)
    b.set_title('Fused keyframe error', loc='left'); b.set_xlabel('time since first keyframe [s]'); b.set_ylabel('error [m]')
    fig.tight_layout(); fig.savefig(out, dpi=130)
