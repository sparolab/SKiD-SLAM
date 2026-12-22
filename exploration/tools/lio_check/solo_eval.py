#!/usr/bin/env python3
"""Run 12 odometry check of one run folder (solo or fleet), offline. GT is used for evaluation only.

usage: solo_eval.py RUN_DIR STREAMS.jsonl RAW.npz [--robots robot1,...] [--eval-tools DIR_WITH_eval_frames.py]

Per robot:
  own error  SE(3) in the LiDAR frame, GT reference at the robot's odometry origin (frame_err.py's rule, 2026-12-18):
             the source_stamp of its "Pose reference initialized ... epoch=1" rosout line; W = GT(t_o) M odom(t_o)^-1
             with the gt_lio_diag.jsonl sample nearest t_o; ATE (RMS), final, max, path, final per 100 m.
  streams    after the still-gate (first gated scan): raw and gated scans lost (stamp gap > 1.5 x median period) and
             late (sim receipt - stamp > the median period: the literal rule; > the sensor's unloaded p99: rule ii);
             odometry out vs gated scans in, delay stamp -> odometry receipt p50/p99/max;
             registered clouds vs odometry by exact stamp (the drone's aerial_sensor_bridge pairs by the nanosecond).
  adapter    lio_odom_adapter's last "published / snapped / unmatched" rosout line.
  gravity    last fastlio_gravity_adapter status, number of FAILED records, latches/resets if logged.
  rtf        sim / wall over the stream checker's rows after sim 30 s.
Prints one JSON object per robot and writes <RUN_DIR>/lio_eval/solo_eval.json.
"""
import argparse, glob, json, os, re, sys
import numpy as np

ap = argparse.ArgumentParser()
ap.add_argument("run"); ap.add_argument("streams"); ap.add_argument("raw")
ap.add_argument("--robots", default="")
# eval_frames.py: by default core/tools/replay of this repository (relative to this file); another checkout with --eval-tools.
ap.add_argument("--eval-tools", default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "..", "core", "tools", "replay"))
a = ap.parse_args()
sys.path.insert(0, a.eval_tools)
try:
    import eval_frames as ef  # noqa: E402
except ImportError:
    sys.exit("eval_frames.py is not in %s: give its folder with --eval-tools" % os.path.normpath(a.eval_tools))

P99 = {"robot1": 0.196, "robot2": 0.101, "robot3": 0.151}
RUN = a.run
rows = [json.loads(l) for l in open(os.path.join(RUN, "gt_lio_diag.jsonl")) if l.strip()]
rosout = []
for f in glob.glob(os.path.join(RUN, "ros_logs", "*", "rosout.log")):
    rosout += open(f, errors="replace").read().splitlines()
robots = [r for r in a.robots.split(",") if r] or sorted({r for row in rows for r in row.get("lio", {})})
M = ef.mounts(RUN)
Z = np.load(a.raw)
key = lambda t: t.strip("/").replace("/", "__")
srows = [json.loads(l) for l in open(a.streams) if l.strip()]
s30 = [r for r in srows if r["sim"] >= 30]
rtf = (s30[-1]["sim"] - s30[0]["sim"]) / (s30[-1]["wall"] - s30[0]["wall"]) if len(s30) > 1 else float("nan")


def arr(t):
    k = key(t)
    v = Z[k] if k in Z.files else np.zeros((0, 2))
    return v.reshape(-1, 2)


def rot_deg(R):
    return float(np.degrees(np.arccos(np.clip((np.trace(R) - 1) / 2, -1, 1))))


out = {}
for r in robots:
    o = {"rtf": rtf}
    # ---- own error, origin-time reference
    t_o = None
    for l in rosout:
        m = re.search(r"Pose reference initialized robot=%s .*?epoch=1 source_stamp=([0-9.]+)" % r, l)
        if m:
            t_o = float(m.group(1)); break
    both = [row for row in rows if r in row.get("gt", {}) and r in row.get("lio", {})]
    if t_o is not None and both and r in M:
        S = np.eye(4); S[:3, 3] = M[r]
        ref = min(both, key=lambda row: abs(row["t"] - t_o))
        W = ef.pose6(ref["gt"][r]) @ S @ np.linalg.inv(ef.pose6(ref["lio"][r]))
        after = [row for row in both if row["t"] >= ref["t"]]
        G = np.array([ef.pose6(row["gt"][r]) @ S for row in after])
        O = np.array([W @ ef.pose6(row["lio"][r]) for row in after])
        e = np.linalg.norm(G[:, :3, 3] - O[:, :3, 3], axis=1)
        er = [rot_deg(np.linalg.inv(o_)[:3, :3] @ g[:3, :3]) for o_, g in zip(O, G)]
        path = float(np.linalg.norm(np.diff(G[:, :3, 3], axis=0), axis=1).sum())
        o.update(origin_t=t_o, ref_sample_dt=ref["t"] - t_o, samples=len(after), t_end=after[-1]["t"], path_m=path,
                 ate_m=float(np.sqrt((e ** 2).mean())), final_m=float(e[-1]), max_m=float(e.max()),
                 per100m=float(100 * e[-1] / max(path, 1e-6)), final_rot_deg=er[-1], max_rot_deg=max(er))
    else:
        o["own_error"] = "no origin line (%s) or no gt+lio samples (%d)" % (t_o, len(both))
    # ---- streams
    pts = arr("/%s/fastlio/points" % r)
    if len(pts):
        g = pts[:, 0].min(); o["gate_t"] = float(g)
        for t in ("velodyne_points", "fastlio/points"):
            v = arr("/%s/%s" % (r, t)); v = v[v[:, 0] >= g]
            st = np.sort(v[:, 0]); d = np.diff(st); med = float(np.median(d)); late = v[:, 1] - v[:, 0]
            o[t] = dict(n=int(len(v)), period=med, lost=int((d > 1.5 * med).sum()),
                        late_literal=int((late > med).sum()), late_rule2=int((late > P99[r]).sum()),
                        late_p50=float(np.median(late)), late_p99=float(np.percentile(late, 99)), late_max=float(late.max()))
        od = arr("/%s/fastlio/odometry" % r); od = od[od[:, 0] >= g]
        pin = pts[pts[:, 0] <= (od[:, 0].max() if len(od) else g)]
        dl = od[:, 1] - od[:, 0]
        o["odometry"] = dict(n=int(len(od)), scans_in=int(len(pin)),
                             scans_without_odometry=int((~np.isin(pin[:, 0], od[:, 0])).sum()),
                             delay_p50=float(np.median(dl)) if len(dl) else None,
                             delay_p99=float(np.percentile(dl, 99)) if len(dl) else None,
                             delay_max=float(dl.max()) if len(dl) else None)
        cr = arr("/%s/fastlio/cloud_registered" % r)
        odc = od[od[:, 0] <= (cr[:, 0].max() if len(cr) else g)]
        o["registered"] = dict(n=int(len(cr)), odometry_until_last=int(len(odc)),
                               odometry_without_cloud_exact=int((~np.isin(odc[:, 0], cr[:, 0])).sum()),
                               clouds_with_off_grid_stamp=int((~np.isin(cr[:, 0], pin[:, 0])).sum()))
    else:
        o["streams"] = "no gated scans"
    # ---- lio_odom_adapter counts
    st = [l for l in rosout if "lio_odom_adapter %s: published" % r in l]
    if st:
        m = re.search(r"published (\d+), stamps snapped (\d+), unmatched (\d+)", st[-1])
        o["adapter"] = dict(published=int(m.group(1)), snapped=int(m.group(2)), unmatched=int(m.group(3)))
    # ---- gravity adapter
    gp = os.path.join(RUN, "%s_gravity_adapter_status.jsonl" % r)
    if os.path.exists(gp):
        gs = [json.loads(l) for l in open(gp) if l.strip()]
        last = gs[-1] if gs else {}
        o["gravity"] = dict(status=last.get("status"), reason=last.get("reason"), GT_used=last.get("GT_used"),
                            failed_records=sum(1 for x in gs if x.get("status") == "FAILED"),
                            latches=last.get("future_latches"), resets=last.get("future_resets"))
    out[r] = o
    print(json.dumps({r: o}, default=float))
os.makedirs(os.path.join(RUN, "lio_eval"), exist_ok=True)
json.dump(out, open(os.path.join(RUN, "lio_eval", "solo_eval.json"), "w"), indent=1, default=float)
