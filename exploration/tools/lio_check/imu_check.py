#!/usr/bin/env python3
"""IMU vs GT per robot: separates plugin, physics (twist vs pose), frame and timing causes.

usage: imu_check.py BAG [--robots robot1,robot2,robot3] [--imu-topic-fmt /{r}/imu/data] [--out DIR]
Prints a table and writes imu_check_<robot>.json. Nothing here feeds an estimator.

Quantities (all in the IMU = level LiDAR reference frame):
  gyro_vs_twist   IMU gyro vs GT body rate from the Gazebo twist (R_WB^T w_W)
  twist_vs_pose   GT twist vs GT body rate from pose differences (is the physics velocity consistent with the pose?)
  gyro_vs_pose    IMU gyro vs pose-difference rate (what an integrating LIO actually needs)
  yaw_ratio       integrated IMU z-rate / GT yaw change over turning segments
  accel           IMU specific force vs GT (second difference of the IMU-point position, 50 ms low-pass) + gravity
  lag             time shift of the IMU that best matches the GT rate (cross-correlation on gyro)
"""
import argparse, json, os, sys
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from lio_common import load_gt, load_imu, gt_lidar, log_so3, MOUNT, yaw_of

G = 9.8  # world gravity of campus_fixed_anchor_three.world


def slope(x, y):
    m = np.isfinite(x) & np.isfinite(y)
    x, y = x[m], y[m]
    return float(np.dot(x, y) / max(np.dot(x, x), 1e-12))


def boxcar(t, x, width):
    """Mean of x over a centered window of `width` s, evaluated at t (cumulative-sum, irregular t)."""
    c = np.vstack([np.zeros((1,) + x.shape[1:]), np.cumsum(x, 0)])
    lo = np.searchsorted(t, t - width / 2); hi = np.searchsorted(t, t + width / 2)
    n = np.maximum(hi - lo, 1)
    return (c[hi] - c[lo]) / n[:, None]


def analyse(bag, robot, imu_topic):
    gt = load_gt(bag, robot)
    tg, pL, R = gt_lidar(gt, robot)
    ti, A, Wi = load_imu(bag, robot, imu_topic)
    out = {"robot": robot, "n_gt": len(tg), "n_imu": len(ti)}
    dtg, dti = np.diff(tg), np.diff(ti)
    out["gt_rate_hz"] = float(1 / np.median(dtg)); out["imu_rate_hz"] = float(1 / np.median(dti))
    out["imu_dt_ms"] = [float(np.min(dti) * 1e3), float(np.median(dti) * 1e3), float(np.max(dti) * 1e3)]
    out["imu_stamp_nonincreasing"] = int((dti <= 0).sum())
    # GT body rate from twist (body axes) and from pose differences (midpoints)
    w_tw = np.einsum("nji,nj->ni", R, gt["w"])
    dR = np.einsum("nji,njk->nik", R[:-1], R[1:])
    w_pose = log_so3(dR) / dtg[:, None]; tm = (tg[:-1] + tg[1:]) / 2
    good = dtg < 5 * np.median(dtg)
    w_pose, tm = w_pose[good], tm[good]
    # pose-difference rate over the IMU's own 5 ms averaging interval [t - dt, t]
    def gt_R_at(tq):
        j = np.clip(np.searchsorted(tg, tq) - 1, 0, len(tg) - 2)
        return R[j], tg[j]
    # interpolate GT twist rate at IMU stamps; and pose-derived mean rate over each IMU interval
    w_tw_i = np.stack([np.interp(ti, tg, w_tw[:, k]) for k in range(3)], 1)
    Rq0, _ = gt_R_at(ti[:-1]); Rq1, _ = gt_R_at(ti[1:])
    w_pi = np.vstack([np.full((1, 3), np.nan), log_so3(np.einsum("nji,njk->nik", Rq0, Rq1)) / dti[:, None]])
    w_tw_m = np.stack([np.interp(tm, tg, w_tw[:, k]) for k in range(3)], 1)
    moving = np.linalg.norm(w_tw_i, axis=1) > 0.05
    out["gyro_vs_twist"] = {"slope_xyz": [slope(w_tw_i[moving, k], Wi[moving, k]) for k in range(3)],
                            "rms_xyz": np.sqrt(np.nanmean((Wi - w_tw_i) ** 2, 0)).tolist(),
                            "mean_err_xyz": np.nanmean(Wi - w_tw_i, 0).tolist()}
    out["twist_vs_pose"] = {"slope_xyz": [slope(w_pose[:, k], w_tw_m[:, k]) for k in range(3)],
                            "rms_xyz": np.sqrt(np.mean((w_tw_m - w_pose) ** 2, 0)).tolist()}
    m2 = moving & np.all(np.isfinite(w_pi), 1)
    out["gyro_vs_pose"] = {"slope_xyz": [slope(w_pi[m2, k], Wi[m2, k]) for k in range(3)],
                           "rms_xyz": np.sqrt(np.nanmean((Wi - w_pi) ** 2, 0)).tolist()}
    # yaw: integrated IMU z (world-z projection) vs GT yaw over the whole run, and |yaw| travelled
    Ri = np.stack([np.interp(ti, tg, R[:, a, b]) for a in range(3) for b in range(3)], 1).reshape(-1, 3, 3)
    wz_world = np.einsum("nij,nj->ni", Ri, Wi)[:, 2]
    yaw_imu = np.concatenate([[0], np.cumsum(0.5 * (wz_world[1:] + wz_world[:-1]) * dti)])
    yaw_gt = np.unwrap(yaw_of(R)); yaw_gt_i = np.interp(ti, tg, yaw_gt) - np.interp(ti[0], tg, yaw_gt)
    abs_gt = np.sum(np.abs(np.diff(yaw_gt_i))); abs_imu = np.sum(np.abs(np.diff(yaw_imu)))
    out["yaw"] = {"gt_net_deg": float(np.degrees(yaw_gt_i[-1])), "imu_net_deg": float(np.degrees(yaw_imu[-1])),
                  "gt_abs_deg": float(np.degrees(abs_gt)), "imu_abs_deg": float(np.degrees(abs_imu)),
                  "abs_ratio": float(abs_imu / max(abs_gt, 1e-9)),
                  "max_drift_deg": float(np.degrees(np.max(np.abs(yaw_imu - yaw_gt_i))))}
    # lag (IMU shifted by +lag matches GT twist best), on gyro norm-weighted all axes
    lags = np.arange(-0.03, 0.0301, 0.001); errs = []
    for L in lags:
        wq = np.stack([np.interp(ti + L, tg, w_tw[:, k]) for k in range(3)], 1)
        errs.append(np.sqrt(np.mean(np.sum((Wi - wq) ** 2, 1))))
    out["lag_s"] = float(lags[int(np.argmin(errs))]); out["lag_rms"] = [float(errs[len(lags) // 2]), float(min(errs))]
    # accelerometer: GT specific force from smoothed second difference of the IMU-point position
    W = 0.05
    tu = np.arange(tg[0] + W, tg[-1] - W, 0.005)
    pu = np.stack([np.interp(tu, tg, pL[:, k]) for k in range(3)], 1)
    vu = np.gradient(pu, tu, axis=0); au = np.gradient(vu, tu, axis=0)
    au = boxcar(tu, au, W)
    Ru = np.stack([np.interp(tu, tg, R[:, a, b]) for a in range(3) for b in range(3)], 1).reshape(-1, 3, 3)
    f_gt = np.einsum("nji,nj->ni", Ru, au + np.array([0, 0, G]))
    A_s = boxcar(ti, A, W)
    A_u = np.stack([np.interp(tu, ti, A_s[:, k]) for k in range(3)], 1)
    ok = (tu > ti[0]) & (tu < ti[-1])
    e = A_u[ok] - f_gt[ok]
    out["accel"] = {"mean_err_xyz": e.mean(0).tolist(), "rms_err_xyz": np.sqrt((e ** 2).mean(0)).tolist(),
                    "norm_median": float(np.median(np.linalg.norm(A, axis=1))),
                    "norm_p1_p99": [float(np.percentile(np.linalg.norm(A, axis=1), q)) for q in (1, 99)],
                    "raw_vs_50ms_std_xyz": np.std(A - A_s, 0).tolist()}
    # stationary noise: segments with GT |w| < 0.01 and |v| < 0.01
    vi = np.linalg.norm(np.stack([np.interp(ti, tg, gt["v"][:, k]) for k in range(3)], 1), axis=1)
    still = (np.linalg.norm(w_tw_i, axis=1) < 0.01) & (vi < 0.01)
    out["still_n"] = int(still.sum())
    if still.sum() > 50:
        out["still"] = {"gyro_std": np.std(Wi[still], 0).tolist(), "gyro_mean": np.mean(Wi[still], 0).tolist(),
                        "acc_std": np.std(A[still], 0).tolist(), "acc_norm_mean": float(np.mean(np.linalg.norm(A[still], axis=1)))}
    # dominant frequency of the gyro error (contact jitter shows as > 20 Hz content)
    e = (Wi - w_tw_i)[:, 2]; e = e[np.isfinite(e)]
    if len(e) > 1024:
        f = np.fft.rfftfreq(len(e), np.median(dti)); P = np.abs(np.fft.rfft(e - e.mean())) ** 2
        out["gyro_z_err_power_above_20hz"] = float(P[f > 20].sum() / max(P.sum(), 1e-12))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("bag"); ap.add_argument("--robots", default="robot1,robot2,robot3")
    ap.add_argument("--imu-topic-fmt", default="/{r}/imu/data"); ap.add_argument("--out", default=".")
    a = ap.parse_args()
    for r in a.robots.split(","):
        res = analyse(a.bag, r, a.imu_topic_fmt.format(r=r))
        json.dump(res, open(os.path.join(a.out, "imu_check_%s.json" % r), "w"), indent=1)
        print(json.dumps(res, indent=1))


if __name__ == "__main__":
    main()
