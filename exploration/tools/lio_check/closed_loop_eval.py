#!/usr/bin/env python3
"""Closed-loop LIO evaluation of one run folder, offline, SE(3) in the LiDAR frame (GT is never a stack input).

usage: closed_loop_eval.py RUN_DIR [--out DIR] [--eval-tools DIR_WITH_eval_frames.py]

Inputs: RUN_DIR/gt_lio_diag.jsonl (2 Hz: Gazebo model pose "gt" + the stack's odometry "lio" = /<r>/state_estimation),
RUN_DIR/skid_merge/{events,fusion}_<r>.jsonl, scene_profile_env.txt (platform -> LiDAR mount, eval_frames.py).
Per robot:
  own   odometry anchored at its true start: W = GT_base(t0) M odom(t0)^-1 (eval_frames.world_from_odom), error of
        W odom(t) vs GT_base(t) M; ATE, final, max, per 100 m, final/max rotation.
  team  after the join: robot1's latest published frame of robot k ("frames" in fusion_robot1.jsonl) times odom_k(t),
        vs W_1^-1 GT_k(t) M_k. The main number. robot1's team error = its own error.
  rigid the best SE(3) fit of the odometry path to the GT path (Umeyama, no scale): the part no placement removes.
Also (all from the same inputs):
  revisits  own keyframes ("keyframe" events, pose = own odometry at the stamp) within 3 m and 30 deg yaw of an earlier
            own keyframe at least 60 s older; counted once per keyframe.
  loops     inter-robot cross_verdict events (accepted or not) with the cross's keyframes, stamps and GT places.
  slips     turns in place after robot k's join: GT yaw rate > 10 deg/s at < 0.15 m/s over consecutive 2 Hz samples,
            merged into episodes; rotation-error jump of the team pose (end - start of the episode, +-1 sample).
Outputs: <out>/closed_loop_eval.json, team_err_<r>.csv (t, own trans/rot, team trans/rot), team_err.png.
"""
import argparse, json, math, os, sys
import numpy as np

ap = argparse.ArgumentParser()
ap.add_argument("run"); ap.add_argument("--out")
# eval_frames.py: by default core/tools/replay of this repository (relative to this file); another checkout with --eval-tools.
ap.add_argument("--eval-tools", default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "..", "core", "tools", "replay"))
a = ap.parse_args()
sys.path.insert(0, a.eval_tools)
try:
    import eval_frames as ef  # noqa: E402
except ImportError:
    sys.exit("eval_frames.py is not in %s: give its folder with --eval-tools" % os.path.normpath(a.eval_tools))

RUN = a.run; OUT = a.out or os.path.join(RUN, "lio_eval"); os.makedirs(OUT, exist_ok=True)
ROBOTS = ("robot1", "robot2", "robot3")


def jl(p):
    if not os.path.exists(p):
        return []
    out = []
    for line in open(p):
        try:
            out.append(json.loads(line))
        except ValueError:
            pass
    return out


def rot_deg(R):
    return math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(R) - 1) / 2))))


rows = jl(os.path.join(RUN, "gt_lio_diag.jsonl"))
M = ef.mounts(RUN)
W = ef.world_from_odom(RUN)
S = {r: np.eye(4) for r in M}
for r in M:
    S[r][:3, 3] = M[r]
tr = {r: dict(t=[], G=[], O=[]) for r in ROBOTS}
for row in rows:
    for r in ROBOTS:
        if r in row.get("gt", {}) and r in row.get("lio", {}) and r in W:
            tr[r]["t"].append(row["t"]); tr[r]["G"].append(ef.pose6(row["gt"][r]) @ S[r])
            tr[r]["O"].append(ef.pose6(row["lio"][r]))
for r in ROBOTS:
    tr[r] = {k: np.array(v) for k, v in tr[r].items()}

# robot1's latest frame of every other robot over time; join time = first frame of that robot
frames = []
for d in jl(os.path.join(RUN, "skid_merge", "fusion_robot1.jsonl")):
    if (d.get("event") == "frames" or d.get("type") == "frames") and "frames" in d:
        frames.append((d.get("replay_time"), {o: ef.pose6_rad(p) for o, p in d["frames"].items()}))


def frame_at(t, r):
    T = None
    for ft, f in frames:
        if ft > t:
            break
        if r in f:
            T = f[r]
    return T


def umeyama_rmse(P, Q):
    mp, mq = P.mean(0), Q.mean(0)
    U, _, Vt = np.linalg.svd((Q - mq).T @ (P - mp))
    D = np.eye(3); D[2, 2] = np.sign(np.linalg.det(U @ Vt))
    R = U @ D @ Vt
    res = Q - (P - mp) @ R.T - mq
    return float(np.sqrt((res ** 2).sum(1).mean()))


res = {"run": os.path.basename(os.path.normpath(RUN)), "rule": __doc__.split("Also")[1].split("Outputs")[0].strip(),
       "note": "team frame = robot1's published frame of the robot (back end estimates robot-to-robot frames only; "
               "keyframe poses are the raw odometry, so 'after back end' = raw)", "robots": {}}
plots = {}
for r in ROBOTS:
    d = tr[r]
    if not len(d["t"]):
        res["robots"][r] = {"missing": True}; continue
    E = np.einsum("nij,njk->nik", np.linalg.inv(np.einsum("ij,njk->nik", W[r], d["O"])), d["G"])
    own_t = np.linalg.norm(E[:, :3, 3], axis=1); own_r = np.array([rot_deg(e[:3, :3]) for e in E])
    path = float(np.linalg.norm(np.diff(d["G"][:, :3, 3], axis=0), axis=1).sum())
    o = dict(path_m=path, own_ate_m=float(np.sqrt((own_t ** 2).mean())), own_final_m=float(own_t[-1]),
             own_max_m=float(own_t.max()), own_per100m=float(100 * own_t[-1] / max(path, 1e-6)),
             own_final_rot_deg=float(own_r[-1]), own_max_rot_deg=float(own_r.max()),
             rigid_fit_rmse_m=umeyama_rmse(d["O"][:, :3, 3], d["G"][:, :3, 3]), t_end=float(d["t"][-1]))
    team_t = np.full(len(d["t"]), np.nan); team_r = np.full(len(d["t"]), np.nan)
    if r == "robot1":
        team_t, team_r = own_t.copy(), own_r.copy(); o["join_t"] = float(d["t"][0])
    else:
        G1 = np.linalg.inv(W["robot1"]) if "robot1" in W else None
        for i, t in enumerate(d["t"]):
            T = frame_at(t, r)
            if T is None or G1 is None:
                continue
            e = np.linalg.inv(T @ d["O"][i]) @ (G1 @ d["G"][i])
            team_t[i] = np.linalg.norm(e[:3, 3]); team_r[i] = rot_deg(e[:3, :3])
        j = np.where(np.isfinite(team_t))[0]
        o["join_t"] = float(d["t"][j[0]]) if len(j) else None
    j = np.isfinite(team_t)
    if j.any():
        o.update(team_ate_m=float(np.sqrt((team_t[j] ** 2).mean())), team_final_m=float(team_t[j][-1]),
                 team_max_m=float(team_t[j].max()), team_final_rot_deg=float(team_r[j][-1]),
                 team_max_rot_deg=float(team_r[j].max()))
    # slips: turns in place after the join
    p = d["G"][:, :3, 3]; yaw = np.unwrap(np.arctan2(d["G"][:, 1, 0], d["G"][:, 0, 0]))
    dt = np.diff(d["t"]); v = np.linalg.norm(np.diff(p[:, :2], axis=0), axis=1) / dt
    wz = np.degrees(np.abs(np.diff(yaw))) / dt
    turn = (wz > 10) & (v < 0.15) & np.isfinite(team_r[1:])
    eps, i = [], 0
    while i < len(turn):
        if turn[i]:
            k = i
            while k + 1 < len(turn) and turn[k + 1]:
                k += 1
            a0, a1 = max(i - 1, 0), min(k + 2, len(d["t"]) - 1)
            eps.append(dict(t0=float(d["t"][i]), t1=float(d["t"][k + 1]),
                            yaw_deg=float(math.degrees(yaw[k + 1] - yaw[i])),
                            rot_err_jump_deg=float(team_r[a1] - team_r[a0]),
                            trans_err_jump_m=float(team_t[a1] - team_t[a0])))
            i = k + 1
        i += 1
    o["slips"] = eps
    o["slips_max_rot_jump_deg"] = max([abs(e["rot_err_jump_deg"]) for e in eps if np.isfinite(e["rot_err_jump_deg"])], default=0.0)
    # own revisits
    kf = [(e.get("stamp"), e.get("keyframe_id")) for e in jl(os.path.join(RUN, "skid_merge", "events_%s.jsonl" % r))
          if e.get("event") == "keyframe" and e.get("robot_id", r) == r]
    kp = []
    for st, kid in kf:
        i = int(np.searchsorted(d["t"], st))
        if 0 < i < len(d["t"]):
            Oi = d["O"][i]; kp.append((st, kid, Oi[:3, 3], math.atan2(Oi[1, 0], Oi[0, 0])))
    rev = []
    for n, (st, kid, pp, yy) in enumerate(kp):
        for st2, kid2, pp2, yy2 in kp[:n]:
            if st - st2 >= 60 and np.linalg.norm(pp - pp2) <= 3 and abs(math.degrees(
                    math.atan2(math.sin(yy - yy2), math.cos(yy - yy2)))) <= 30:
                rev.append(dict(keyframe=kid, t=st, earlier=kid2, t_earlier=st2)); break
    o["keyframes"] = len(kp); o["own_revisits"] = len(rev); o["own_revisit_list"] = rev[:200]
    res["robots"][r] = o
    plots[r] = (d["t"], own_t, own_r, team_t, team_r)
    np.savetxt(os.path.join(OUT, "team_err_%s.csv" % r), np.c_[d["t"], own_t, own_r, team_t, team_r],
               fmt="%.3f", delimiter=",", header="t_s,own_trans_m,own_rot_deg,team_trans_m,team_rot_deg", comments="")

# inter-robot loops (cross + cross_verdict), with GT places
cross = {}
for r in ROBOTS:
    for e in jl(os.path.join(RUN, "skid_merge", "events_%s.jsonl" % r)):
        if e.get("event") == "cross":
            cross[(r, e["cross_id"])] = e
loops = []
for r in ROBOTS:
    for e in jl(os.path.join(RUN, "skid_merge", "events_%s.jsonl" % r)):
        if e.get("event") == "cross_verdict":
            c = cross.get((r, e.get("cross_id")), {})
            row = dict(at=r, cross_id=e.get("cross_id"), stamp=e.get("stamp"), accepted=e.get("accepted"),
                       gate=e.get("gate"), stage=c.get("stage"), target=c.get("target_robot_id"),
                       source=c.get("source_robot_id"), target_kf=c.get("target_keyframe_id"),
                       source_kf=c.get("source_keyframe_id"), fit=c.get("fit"))
            st = e.get("stamp")
            for k in ("target", "source"):
                rb = row[k]
                if rb in tr and len(tr[rb]["t"]) and st is not None:
                    i = min(int(np.searchsorted(tr[rb]["t"], st)), len(tr[rb]["t"]) - 1)
                    row[k + "_gt_xy"] = [round(float(x), 2) for x in tr[rb]["G"][i][:2, 3]]
            loops.append(row)
res["inter_robot_loops"] = loops
res["inter_robot_loops_accepted"] = sum(1 for l in loops if l["accepted"])
json.dump(res, open(os.path.join(OUT, "closed_loop_eval.json"), "w"), indent=1)

try:
    import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
    fig, ax = plt.subplots(2, 1, figsize=(9, 6), sharex=True)
    for r, (t, ot, orr, tt, trr) in plots.items():
        l, = ax[0].plot(t, tt, label=r + " team"); ax[0].plot(t, ot, "--", color=l.get_color(), lw=0.8, label=r + " own")
        ax[1].plot(t, trr, color=l.get_color()); ax[1].plot(t, orr, "--", color=l.get_color(), lw=0.8)
    ax[0].set_ylabel("translation error (m)"); ax[1].set_ylabel("rotation error (deg)"); ax[1].set_xlabel("sim time (s)")
    ax[0].legend(fontsize=7, ncol=3); ax[0].set_title(res["run"] + ": team frame (solid) / own (dashed), LiDAR frame")
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "team_err.png"), dpi=110)
except Exception as ex:  # plot is optional
    print("plot skipped:", ex)

for r, o in res["robots"].items():
    if o.get("missing"):
        print(r, "MISSING"); continue
    print("%s path %.0f m | own ATE %.2f final %.2f (%.2f/100 m) rot %.1f deg | team ATE %s final %s rot %s | "
          "rigid %.2f | join %s | revisits %d | slips %d (max jump %.1f deg)" % (
              r, o["path_m"], o["own_ate_m"], o["own_final_m"], o["own_per100m"], o["own_final_rot_deg"],
              "%.2f" % o["team_ate_m"] if "team_ate_m" in o else "-", "%.2f" % o["team_final_m"] if "team_final_m" in o else "-",
              "%.1f" % o["team_final_rot_deg"] if "team_final_rot_deg" in o else "-", o["rigid_fit_rmse_m"],
              o["join_t"], o["own_revisits"], len(o["slips"]), o["slips_max_rot_jump_deg"]))
print("inter-robot loops %d (accepted %d)" % (len(loops), res["inter_robot_loops_accepted"]))
