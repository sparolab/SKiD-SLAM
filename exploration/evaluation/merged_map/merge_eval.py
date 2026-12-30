#!/usr/bin/env python3
"""Merge error against GT in the LiDAR frame (eval_frames.py), for a replay output or an online run's skid_merge.

    merge_eval.py RUN_DIR [--merge DIR] [--central EVENTS.jsonl] [--label NAME] [--old] [--mount robotN=x,y,z]
                  [--robots robot1,robot2,robot3]

RUN_DIR: the run folder with gt_lio_diag.jsonl and scene_profile_env.txt (platforms -> LiDAR mounts).
--merge: a folder with events_<robot>.jsonl / fusion_<robot>.jsonl (skid_replay --out, or <run>/skid_merge).
--central: the events.jsonl of a central Commerge++ server (commergepp_join lines), when the run had one.
Estimates: every "join" (T = target <- source), each robot's last published frame graph ("frames": the other
robots' frames in its own), and the central joins. CSV on stdout: one line per estimate, error vs the LiDAR-frame
GT (xy m, |yaw| deg, 3D m, rotation deg); with --old also vs the SE(2) GT without the LiDAR mount (xy m, |yaw| deg)."""
import argparse
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import eval_frames as ef  # noqa: E402

ROBOTS = ("robot1", "robot2", "robot3")


def lines(path):
    if not os.path.exists(path):
        return
    for line in open(path, errors="replace"):
        try:
            yield json.loads(line)
        except ValueError:
            pass


def estimates(merge, central, robots=ROBOTS):
    out = []
    if merge:
        for r in robots:
            for d in lines(os.path.join(merge, "events_%s.jsonl" % r)):
                if d.get("event") == "join":
                    out.append(("join", r, d.get("stamp", d.get("replay_time")), d["target_robot_id"],
                                d["source_robot_id"], np.array(d["T"])))
            last = None
            for d in lines(os.path.join(merge, "fusion_%s.jsonl" % r)):
                if (d.get("event") == "frames" or d.get("type") == "frames") and "frames" in d:
                    last = d
            for d in lines(os.path.join(merge, "graph_%s.jsonl" % r)):
                if d.get("type") == "frames" and "frames" in d:
                    last = d
            if last:
                for o, p in last["frames"].items():
                    if o != r:
                        out.append(("final_frame", r, last.get("replay_time"), r, o, ef.pose6_rad(p)))
    if central:
        for d in lines(central):
            if d.get("event") == "commergepp_join":
                out.append(("central_join", "server", d.get("stamp"), d["target_robot_id"], d["source_robot_id"],
                            np.array(d["T"])))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run")
    ap.add_argument("--merge")
    ap.add_argument("--central")
    ap.add_argument("--label")
    ap.add_argument("--old", action="store_true")
    ap.add_argument("--mount", action="append")
    ap.add_argument("--no-header", action="store_true")
    ap.add_argument("--robots", default=",".join(ROBOTS), help="the fleet, in order (default: the three robots)")
    a = ap.parse_args()
    label = a.label or os.path.basename(a.run.rstrip("/"))
    robots = tuple(r for r in a.robots.split(",") if r)
    W = ef.world_from_odom(a.run, robots, overrides=a.mount)
    W0 = ef.world_from_odom_old(a.run, robots) if a.old else None
    if not a.no_header:
        print("label,kind,holder,stamp,target,source,xy_m,yaw_deg,t3d_m,rot_deg" + (",old_xy_m,old_yaw_deg" if a.old else ""))
    for kind, holder, stamp, tgt, src, T in estimates(a.merge, a.central, robots):
        if tgt not in W or src not in W:
            continue
        e = ef.error(ef.gt_pair(W, tgt, src), T)
        row = [label, kind, holder, "%.2f" % stamp if stamp is not None else "", tgt, src,
               "%.3f" % e[0], "%.2f" % e[1], "%.3f" % e[2], "%.2f" % e[3]]
        if a.old:
            o = ef.error(ef.gt_pair(W0, tgt, src), T)
            row += ["%.3f" % o[0], "%.2f" % o[1]]
        print(",".join(row))


if __name__ == "__main__":
    main()
