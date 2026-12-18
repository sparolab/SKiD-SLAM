#!/usr/bin/env python3
"""SO(3) integration test: gyro (and GT twist) integrated over windows from the GT start attitude vs GT attitude.
usage: gyro_integrate.py BAG ROBOT [--imu-topic T]. Prints rotation error (deg) after 1/5/10/30 s windows:
median and p95 over all window starts, for (a) the IMU gyro, (b) the GT twist (physics velocity vs pose)."""
import argparse, os, sys
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from lio_common import load_gt, load_imu, exp_so3, log_so3, interp_pose

ap = argparse.ArgumentParser(); ap.add_argument("bag"); ap.add_argument("robot"); ap.add_argument("--imu-topic")
a = ap.parse_args()
gt = load_gt(a.bag, a.robot); tg, R = gt["t"], gt["R"]
ti, A, W = load_imu(a.bag, a.robot, a.imu_topic)
ok, _, Ri = interp_pose(tg, gt["p"], R, ti)
ti, W = ti[ok], W[ok]
wtw = np.einsum("nji,nj->ni", R, gt["w"])  # GT twist in body axes at GT stamps
def integrate(t, w, R0, i0, i1):
    Rc = R0.copy()
    for k in range(i0, i1):
        Rc = Rc @ exp_so3(w[k] * (t[k + 1] - t[k]))
    return Rc
for win in (1, 5, 10, 30):
    e_imu, e_tw = [], []
    for s in np.arange(ti[0], ti[-1] - win, max(win / 2, 1.0)):
        i0 = np.searchsorted(ti, s); i1 = np.searchsorted(ti, s + win)
        # IMU sample k covers (t_{k-1}, t_k]: integrate w[k+1] over [t_k, t_{k+1}]
        Rc = Ri[i0].copy()
        for k in range(i0, i1):
            Rc = Rc @ exp_so3(W[k + 1] * (ti[k + 1] - ti[k]))
        e_imu.append(np.degrees(np.linalg.norm(log_so3(Ri[i1].T @ Rc))))
        g0 = np.searchsorted(tg, s); g1 = np.searchsorted(tg, s + win)
        Rt = integrate(tg, wtw, R[g0], g0, g1)
        e_tw.append(np.degrees(np.linalg.norm(log_so3(R[g1].T @ Rt))))
    print("%s win %2d s: IMU-integrated err median %.3f p95 %.3f deg | GT-twist-integrated err median %.3f p95 %.3f deg (n=%d)" % (
        a.robot, win, np.median(e_imu), np.percentile(e_imu, 95), np.median(e_tw), np.percentile(e_tw, 95), len(e_imu)))
