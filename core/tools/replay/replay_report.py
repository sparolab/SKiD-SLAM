#!/usr/bin/env python3
"""What the merge back end did in one skid_replay output, per robot pair and per robot.

    replay_report.py RUN_DIR REPLAY_OUT [--robots robot1,...,robot4] [--json OUT.json] [--wrong-m 3]

RUN_DIR: the run folder the replay read. An online run's skid_merge folder works too (no bytes
then). Errors against ground truth in the LiDAR frame (eval_frames.py), at the teammate's frame origin (xy).
  pairs       holder's worker join (time, xy error); the first "frames" record of the holder with the teammate (time,
              error), the last one (error), the largest error on the way, the time since which it stays <= --wrong-m
  registrations   holder's own crosses with the teammate: before / after its join, wrong ones (xy error at the source
              keyframe > --wrong-m), those the worker rejected (cross_dropped by reason; level, RSSI gate), and the SKiD
              PCM: decisions, crosses it holds, its last accepted set, wrong ones in it
  workers     ms per keyframe record (wall time in the Commerge++ worker): mean, median, 95 %, max, sum
  bytes       per unordered pair and message type as the link model counted them: sent, not delivered"""
import argparse
import csv
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', '..', 'exploration', 'evaluation', 'merged_map'))
import eval_frames as ef  # noqa: E402
from merge_eval import lines  # noqa: E402

inv = np.linalg.inv


def xy_yaw(G, T):
    e = ef.error(G, T)
    return round(e[0], 3), round(e[1], 2)


def holder(out, r, robots, W, wrong_m):
    mates = {o: dict(join_t=None, crosses=dict(before=0, after=0), wrong=dict(before=0, after=0), level_rejected=0,
                     rssi_rejected=0, dropped={}, pcm=0, pcm_loops=0, pcm_accepted=0, pcm_accepted_wrong=0,
                     frames=0) for o in robots if o != r}
    ms, bad, injected = [], set(), []
    for e in lines(os.path.join(out, "events_%s.jsonl" % r)):
        ev = e.get("event")
        if ev == "keyframe":
            ms.append(e["ms"])
        elif ev == "replay_injected":
            injected.append({k: e[k] for k in ("stamp", "stage", "cross_ids", "passed", "target_robot_id", "source_robot_id")})
        if ev not in ("cross", "join", "level_rejected", "rssi_rejected"):
            continue
        a, b = e["target_robot_id"], e["source_robot_id"]
        if r not in (a, b):
            continue
        m = mates[b if a == r else a]
        if ev == "join":
            m.update(join_t=round(e["stamp"], 1), join_clique=e["clique"])
            m["join_xy_m"], m["join_yaw_deg"] = xy_yaw(ef.gt_pair(W, a, b), np.array(e["T"]))
        elif ev == "cross":
            Xb = np.array(e["X_source"])
            H = np.array(e["X_target"]) @ np.array(e["T"]) @ inv(Xb)
            stage = "before" if e["stage"] == "before_join" else "after"
            m["crosses"][stage] += 1
            if np.linalg.norm(((H - ef.gt_pair(W, a, b)) @ Xb[:, 3])[:2]) > wrong_m:
                m["wrong"][stage] += 1
                bad.add(e["cross_id"])
        else:
            m[ev] += 1
    for e in lines(os.path.join(out, "fusion_%s.jsonl" % r)):
        ev = e.get("event")
        if ev == "pcm":
            m = mates[e["other"]]
            m["pcm"] += 1
            m["pcm_loops"], m["pcm_accepted"] = len(e["loops"]), len(e["accepted"])
            m["pcm_accepted_wrong"] = sum(i in bad for i in e["accepted"])
        elif ev == "cross_dropped":
            d = mates[e["other"]]["dropped"]
            d[e["reason"]] = d.get(e["reason"], 0) + 1
        elif ev == "frames":
            for o, p in e["frames"].items():
                if o == r:
                    continue
                m, t = mates[o], round(e["replay_time"], 1)
                xy, yaw = xy_yaw(ef.gt_pair(W, r, o), ef.pose6_rad(p))
                if not m["frames"]:
                    m.update(first_t=t, first_xy_m=xy, max_xy_m=xy, good_since=None)
                m["frames"] += 1
                m.update(last_t=t, last_xy_m=xy, last_yaw_deg=yaw, max_xy_m=max(xy, m["max_xy_m"]))
                if xy > wrong_m:
                    m["good_since"] = None
                elif m["good_since"] is None:
                    m["good_since"] = t
    ms.sort()
    n = len(ms)
    work = dict(records=n, mean=round(sum(ms) / n, 1), median=round(ms[n // 2], 1), p95=round(ms[int(0.95 * n)], 1),
                max=round(ms[-1], 1), total_s=round(sum(ms) / 1e3, 1)) if n else {}
    return mates, work, injected


def link_bytes(out):
    path, total = os.path.join(out, "link_log.csv"), {}
    if not os.path.exists(path):
        return total
    for d in csv.DictReader(open(path)):
        t = total.setdefault("-".join(sorted((d["from"], d["to"]))), {}).setdefault(d["type"], [0, 0, 0])
        t[0] += 1
        t[1] += int(d["bytes"])
        t[2] += int(d["bytes"]) if float(d["delivered"]) < 0 else 0
    return total


def link_up(out):
    path, up = os.path.join(out, "link_state.csv"), {}
    if os.path.exists(path):
        for d in csv.DictReader(open(path)):
            up.setdefault("-".join(sorted((d["a"], d["b"]))), []).append(int(d["up"]))
    return {p: round(sum(v) / len(v), 3) for p, v in up.items()}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run")
    ap.add_argument("out")
    ap.add_argument("--robots", default="robot1,robot2,robot3")
    ap.add_argument("--json")
    ap.add_argument("--wrong-m", type=float, default=3.0)
    a = ap.parse_args()
    robots = a.robots.split(",")
    W = ef.world_from_odom(a.run, robots)
    rep = dict(pairs={}, workers={}, injected={}, bytes=link_bytes(a.out), link_up=link_up(a.out))
    for r in robots:
        rep["pairs"][r], rep["workers"][r], rep["injected"][r] = holder(a.out, r, robots, W, a.wrong_m)
    if a.json:
        with open(a.json, "w") as f:
            json.dump(rep, f, indent=1)
    show = lambda v: "-" if v is None else str(v)
    print("holder,mate,join_t,join_xy_m,first_frame_t,first_xy_m,max_xy_m,good_since,last_t,last_xy_m,last_yaw_deg")
    for r, mates in rep["pairs"].items():
        for o, m in mates.items():
            print(",".join([r, o] + [show(m.get(k)) for k in ("join_t", "join_xy_m", "first_t", "first_xy_m", "max_xy_m",
                                                             "good_since", "last_t", "last_xy_m", "last_yaw_deg")]))
    print("\nholder,mate,crosses_before,crosses_after,wrong_before,wrong_after,level_rejected,rssi_rejected,dropped,"
          "pcm_decisions,pcm_loops,pcm_accepted,pcm_accepted_wrong")
    for r, mates in rep["pairs"].items():
        for o, m in mates.items():
            print(",".join(str(v) for v in (r, o, m["crosses"]["before"], m["crosses"]["after"], m["wrong"]["before"],
                                            m["wrong"]["after"], m["level_rejected"], m["rssi_rejected"],
                                            ";".join("%s:%d" % x for x in sorted(m["dropped"].items())) or 0, m["pcm"],
                                            m["pcm_loops"], m["pcm_accepted"], m["pcm_accepted_wrong"])))
    print("\nworker," + ",".join(("records", "mean_ms", "median_ms", "p95_ms", "max_ms", "total_s")))
    for r, w in rep["workers"].items():
        print(",".join([r] + [str(v) for v in w.values()]))
    if rep["bytes"]:
        print("\npair,link_up,total_bytes,undelivered_bytes,per_type(count:bytes)")
    for p, types in sorted(rep["bytes"].items()):
        print(",".join([p, show(rep["link_up"].get(p)), str(sum(v[1] for v in types.values())),
                        str(sum(v[2] for v in types.values())),
                        ";".join("%s %d:%d" % (k, v[0], v[1]) for k, v in sorted(types.items()))]))
    for r, w in rep["injected"].items():
        for e in w:
            print("injected at %s: %s" % (r, json.dumps(e)))


if __name__ == "__main__":
    main()
