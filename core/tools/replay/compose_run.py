#!/usr/bin/env python3
"""A run folder for skid_replay with a 4th robot taken from another run of the same scene.

    compose_run.py --base RUN_DIR --fourth RUN_DIR:robotN --out DIR [--robots robot1,robot2,robot3]
                   [--until S] [--start S] [--name robot4]

Written to DIR (nothing in the two runs is changed):
  keyframes/<robot>.kfdump   the records with stamp <= --until, byte for byte; the 4th robot's from --start on
  gt_lio_diag.jsonl          the base run's "gt" / "lio" of its robots and the donor's of the 4th, by time
  scene_profile_env.txt      the platform of each robot (LiDAR mounts of eval_frames.py) and SKID_DRONE_MODE
  <robot>_rf_arrival_level.jsonl   links, where the robot has one
  compose.json               what came from where
Time: every run of a scene starts its simulated clock at 0 with the robots at their start poses; the stamps are used
as they are (no offset). --until defaults to the last keyframe of the shorter run.
Nothing about the radio is copied: skid_replay computes every link (also inside one run) from the keyframe positions.
What a composed run cannot have: the 4th robot in the others' scans, and any reaction of the robots to each other."""
import argparse
import json
import os
import struct

MAGIC, HEAD = 0x3144464B, 4 + 8 + 8 + 8 + 128 + 128 + 4


def records(path):
    """(stamp, id, raw bytes) of each whole record (format: core/include/skid_slam/replay/kfdump.hpp)"""
    size = os.path.getsize(path)
    with open(path, "rb") as f:
        while True:
            at = f.tell()
            head = f.read(HEAD)
            if len(head) < HEAD:
                return
            magic, k, stamp = struct.unpack_from("<IQd", head)
            if magic != MAGIC:
                raise ValueError("bad magic in " + path)
            tokens = struct.unpack_from("<I", head, HEAD - 4)[0]
            f.seek(at + HEAD + 32 * tokens)
            n = f.read(4)
            if len(n) < 4:
                return
            end = at + HEAD + 32 * tokens + 4 + 12 * struct.unpack("<I", n)[0]
            if end > size:
                return
            f.seek(at)
            yield stamp, k, f.read(end - at)


def last_stamp(path):
    t = 0.0
    for t, _, _ in records(path):
        pass
    return t


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--base", required=True)
    ap.add_argument("--fourth", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--robots", default="robot1,robot2,robot3")
    ap.add_argument("--name", default="robot4")
    ap.add_argument("--until", type=float)
    ap.add_argument("--start", type=float, default=0.0)
    a = ap.parse_args()
    donor, was = a.fourth.rsplit(":", 1)
    source = {r: (a.base, r) for r in a.robots.split(",")}
    if a.name in source:
        ap.error("--name is already a robot of the base run")
    source[a.name] = (donor, was)
    dump = {r: os.path.join(run, "keyframes", n + ".kfdump") for r, (run, n) in source.items()}
    until = a.until if a.until is not None else min(max(last_stamp(dump[r]) for r in a.robots.split(",")),
                                                    last_stamp(dump[a.name]))
    os.makedirs(os.path.join(a.out, "keyframes"))
    said = {}
    for r in source:
        n, first, last = 0, None, None
        with open(os.path.join(a.out, "keyframes", r + ".kfdump"), "wb") as f:
            for stamp, _, raw in records(dump[r]):
                if stamp > until or (r == a.name and stamp < a.start):
                    continue
                f.write(raw)
                n, first, last = n + 1, stamp if first is None else first, stamp
        said[r] = dict(run=os.path.basename(source[r][0].rstrip("/")), robot=source[r][1], keyframes=n, first=first, last=last)
        arrival = os.path.join(source[r][0], source[r][1] + "_rf_arrival_level.jsonl")
        if os.path.exists(arrival):
            os.symlink(os.path.relpath(arrival, a.out), os.path.join(a.out, r + "_rf_arrival_level.jsonl"))
    rows = []
    for run in dict.fromkeys(run for run, _ in source.values()):
        mine = {n: r for r, (q, n) in source.items() if q == run}
        for line in open(os.path.join(run, "gt_lio_diag.jsonl"), errors="replace"):
            try:
                d = json.loads(line)
            except ValueError:
                continue
            if d["t"] <= until + 1:
                rows.append((d["t"], {k: {mine[n]: v for n, v in d.get(k, {}).items() if n in mine} for k in ("gt", "lio")}))
    rows.sort(key=lambda x: x[0])
    with open(os.path.join(a.out, "gt_lio_diag.jsonl"), "w") as f:
        for t, d in rows:
            f.write(json.dumps(dict(t=t, **d)) + "\n")
    env = {}
    for run in (a.base, donor):
        env[run] = dict(x.strip().split("=", 1) for x in open(os.path.join(run, "scene_profile_env.txt")) if "=" in x)
    with open(os.path.join(a.out, "scene_profile_env.txt"), "w") as f:
        for r, (run, n) in source.items():
            f.write("SKID_R%s_PLATFORM=%s\n" % (r[-1], env[run]["SKID_R%s_PLATFORM" % n[-1]]))
        f.write("SKID_DRONE_MODE=%s\n" % env[a.base].get("SKID_DRONE_MODE", "planar"))
    json.dump(dict(robots=said, until=until, start=a.start, time_offset_s=0.0), open(os.path.join(a.out, "compose.json"), "w"),
              indent=1)
    print(json.dumps(said, indent=1))


if __name__ == "__main__":
    main()
