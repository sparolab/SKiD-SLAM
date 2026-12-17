#!/usr/bin/env python3
"""Evaluate a TUM trajectory of the level LiDAR frame against GT, in SE(3), anchored at the true start pose.

usage: eval_traj.py RAW_BAG ROBOT EST_TUM [--label NAME] [--json OUT]
Anchor (no fitting): T_W_L(t) = T_W_L_gt(t0) * T_est(t0)^-1 * T_est(t), t0 = first estimate stamp.
GT LiDAR pose = GT body pose * mount (lio_common.MOUNT), as in followup_frames.py.
Reports ATE RMSE, final error, translation drift (% of GT path length) and yaw drift (deg/m), the worst moment
(largest error and largest 10 s error growth), max rotation error, and a divergence flag
(error > 5 m, or > 10 % of path, or the estimate ends > 5 s before the input / has non-finite values).
"""
import argparse, json, os, sys
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from lio_common import load_gt, gt_lidar, interp_pose, quat_to_R, log_so3, yaw_of


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("bag"); ap.add_argument("robot"); ap.add_argument("est")
    ap.add_argument("--label", default=""); ap.add_argument("--json")
    ap.add_argument("--input-end", type=float, help="last input scan stamp (to detect an early stop)")
    a = ap.parse_args()
    E = np.loadtxt(a.est, ndmin=2)
    res = {"robot": a.robot, "label": a.label, "n": int(len(E))}
    finite = np.all(np.isfinite(E), 1)
    if len(E) < 2:
        res["diverged"] = True; res["why"] = "no output"; print(json.dumps(res)); return
    gt = load_gt(a.bag, a.robot)
    tg, pg, Rg = gt_lidar(gt, a.robot)
    E = E[finite] if finite.all() else E[:np.argmin(finite)]
    te, pe, Re = E[:, 0], E[:, 1:4], quat_to_R(E[:, 4:8])
    ok, pG, RG = interp_pose(tg, pg, Rg, te)
    te, pe, Re = te[ok], pe[ok], Re[ok]
    # anchor at the true start pose
    RA = RG[0] @ Re[0].T
    tA = pG[0] - RA @ pe[0]
    pW = pe @ RA.T + tA
    RW = np.einsum("ij,njk->nik", RA, Re)
    et = np.linalg.norm(pW - pG, axis=1)
    er = np.degrees(np.linalg.norm(log_so3(np.einsum("nji,njk->nik", RG, RW)), axis=1))
    eyaw = np.degrees(np.angle(np.exp(1j * (yaw_of(RW) - yaw_of(RG)))))
    path = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(pG, axis=0), axis=1))])
    L = float(path[-1])
    # largest 10 s error growth
    j = np.searchsorted(te, te + 10.0).clip(max=len(te) - 1)
    growth = et[j] - et; k = int(np.argmax(growth))
    res.update({
        "duration_s": float(te[-1] - te[0]), "path_m": L,
        "ate_rmse_m": float(np.sqrt(np.mean(et ** 2))), "final_err_m": float(et[-1]),
        "max_err_m": float(et.max()), "t_max_err_s": float(te[np.argmax(et)] - te[0]),
        "final_rot_err_deg": float(er[-1]), "max_rot_err_deg": float(er.max()),
        "final_yaw_err_deg": float(eyaw[-1]),
        "trans_drift_pct": float(100 * et[-1] / max(L, 1e-9)),
        "yaw_drift_deg_per_m": float(abs(eyaw[-1]) / max(L, 1e-9)),
        "worst_10s_growth_m": float(growth[k]), "t_worst_10s_s": float(te[k] - te[0]),
        "nonfinite": bool(not finite.all()),
    })
    early = a.input_end is not None and a.input_end - te[-1] > 5.0
    res["ends_early"] = bool(early)
    res["diverged"] = bool(et.max() > 5.0 or et.max() > 0.1 * max(L, 1.0) or early or not finite.all())
    print(json.dumps(res, indent=1))
    if a.json:
        json.dump(res, open(a.json, "w"), indent=1)
        np.savetxt(a.json.replace(".json", "_err.csv"), np.c_[te - te[0], et, er, eyaw, path],
                   fmt="%.4f", header="t_s trans_err_m rot_err_deg yaw_err_deg path_m")


if __name__ == "__main__":
    main()
