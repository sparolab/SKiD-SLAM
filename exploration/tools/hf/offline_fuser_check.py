#!/usr/bin/env python3
"""Offline check of hf_odom_fuser's frame conversion on a recorded run (no ROS).

usage: offline_fuser_check.py FASTLIO.tum HF_OPT.tum GT_LIO_DIAG.jsonl [--robot robot2] [--latency 0.1,0.3]
  FASTLIO.tum  FAST-LIO camera_init -> body (level velodyne), scan stamps (e.g. IM's fastlio/odometry.tum)
  HF_OPT.tum   HF real-time smoother world_holistic_fusion_ -> hf_imu (/holistic_fusion/opt_odometry_world_imu)
  GT           gt_lio_diag.jsonl of the run: Gazebo base pose at 2 Hz (x y z roll pitch yaw[deg])
The HF stream is replayed into HfFuser as if each HF state arrived LATENCY s after its stamp (the fuser only has HF states
that have arrived); the output is one pose per FAST-LIO scan. Each trajectory (FAST-LIO, HF, fuser output) is evaluated the
same way: velodyne = base * (0.25, 0, 0.45) (ANYmal), anchored at the first GT sample it covers
(W = GT_L(t0) odom(t0)^-1), error |W odom(t) - GT_L(t)| at the GT samples: ATE RMSE, final, max (m), final rotation (deg).
"""
import argparse, importlib.util, json, os
import numpy as np
from scipy.spatial.transform import Rotation as Rot

HERE = os.path.dirname(os.path.realpath(__file__))
_spec = importlib.util.spec_from_file_location(
    "hf_odom_fuser", os.path.join(HERE, "..", "..", "envs", "common", "ros1", "skid_exploration", "scripts", "hf_odom_fuser.py"))
hf = importlib.util.module_from_spec(_spec); _spec.loader.exec_module(hf)
MOUNT = hf.make_T([0.25, 0.0, 0.45], [0, 0, 0, 1])


def tum(p):
    a = np.loadtxt(p, comments="#")
    return a[:, 0], a[:, 1:4], a[:, 4:8]


def at(ts, Ts, t):
    i = np.searchsorted(ts, t)
    if i == 0 or i >= len(ts):
        return None
    a = (t - ts[i - 1]) / (ts[i] - ts[i - 1])
    T = np.eye(4)
    T[:3, 3] = (1 - a) * Ts[i - 1][:3, 3] + a * Ts[i][:3, 3]
    r0, r1 = hf._from_matrix(Ts[i - 1][:3, :3]), hf._from_matrix(Ts[i][:3, :3])
    T[:3, :3] = hf._as_matrix(r0 * Rot.from_rotvec(a * (r0.inv() * r1).as_rotvec()))
    return T


def evaluate(ts, Ts, gt, t_anchor=None):
    W, errs, rot = None, [], 0.0
    for t, G in gt:
        if t_anchor is not None and t < t_anchor:
            continue
        O = at(ts, Ts, t)
        if O is None:
            continue
        if W is None:
            W = G @ hf.inv_T(O)
        E = hf.inv_T(G) @ (W @ O)
        errs.append(np.linalg.norm(E[:3, 3])); rot = np.degrees(hf.rot_angle(E[:3, :3]))
    e = np.array(errs)
    return {"n": len(e), "ate": float(np.sqrt(np.mean(e ** 2))), "final": float(e[-1]), "max": float(e.max()),
            "final_rot_deg": float(rot)}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("fastlio"); ap.add_argument("hf"); ap.add_argument("gt")
    ap.add_argument("--robot", default="robot2"); ap.add_argument("--latency", default="0.0,0.1,0.3")
    a = ap.parse_args()
    gt = []
    for line in open(a.gt):
        d = json.loads(line)
        g = d.get("gt", {}).get(a.robot)
        if g:
            gt.append((d["t"], hf.make_T(g[:3], Rot.from_euler("xyz", np.radians(g[3:6])).as_quat()) @ MOUNT))
    ft, fp, fq = tum(a.fastlio); ht, hp, hq = tum(a.hf)
    FT = [hf.make_T(p, q) for p, q in zip(fp, fq)]
    HT = [hf.make_T(p, q) for p, q in zip(hp, hq)]
    # common anchor: the first GT sample both FAST-LIO and HF cover (HF starts later than FAST-LIO)
    ta = next(t for t, _ in gt if t > max(ft[0], ht[0]))
    res = {"anchor_common_t": ta,
           "own_anchor": {"fastlio": evaluate(ft, FT, gt), "hf_opt": evaluate(ht, HT, gt)},
           "fastlio": evaluate(ft, FT, gt, ta), "hf_opt": evaluate(ht, HT, gt, ta)}
    for lat in [float(x) for x in a.latency.split(",")]:
        f = hf.HfFuser()
        ev = sorted([(t, 1, i) for i, t in enumerate(ft)] + [(t + lat, 0, i) for i, t in enumerate(ht)])
        ot, OT = [], []
        for _, kind, i in ev:
            if kind == 0:
                f.add_hf(int(round(ht[i] * 1e9)), hp[i], hq[i])
            else:
                out = f.add_fastlio(int(round(ft[i] * 1e9)), fp[i], fq[i])
                if out is not None:
                    ot.append(out[0] * 1e-9); OT.append(hf.make_T(out[1], out[2]))
        r = evaluate(np.array(ot), OT, gt, ta)
        r["own_anchor"] = evaluate(np.array(ot), OT, gt)
        # conversion residual: output vs A * HF(t_s) at the scan stamps HF covers (what is left is FAST-LIO's relative
        # motion over the HF-state -> scan gap)
        dp, dr = [], []
        for t, O in zip(ot, OT):
            if t < ht[0] + lat + 0.2:
                continue
            H = at(ht, HT, t)
            if H is None:
                continue
            D = hf.inv_T(f.A @ H) @ O
            dp.append(np.linalg.norm(D[:3, 3])); dr.append(np.degrees(hf.rot_angle(D[:3, :3])))
        r["vs_A_hf_p50_p99_max_m"] = [float(np.percentile(dp, 50)), float(np.percentile(dp, 99)), float(max(dp))]
        r["vs_A_hf_p99_deg"] = float(np.percentile(dr, 99))
        r.update(hf_used=f.hf_used, hf_dropped_old=f.hf_dropped_old, jumps=f.jumps,
                 anchor_rpy_deg=np.round(np.degrees(hf._from_matrix(f.A[:3, :3]).as_euler("xyz")), 3).tolist(),
                 anchor_t_m=np.round(f.A[:3, 3], 3).tolist())
        res["fuser_latency_%.2fs" % lat] = r
    print(json.dumps(res, indent=1))


if __name__ == "__main__":
    main()
