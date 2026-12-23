#!/usr/bin/env python3
"""Small inputs of coop_replay from a stored exploration run (the large ones, coop_known_*.bin and keyframes/*.kfdump,
coop_replay reads itself).

  coop_replay_prep.py <run dir> <out.txt>

Writes: the merge time tj (last "joined" with common_from_own + 1 s, as the offline test), per robot its platform,
achieved speed at tj (coop_status speed_achieved; else path / moving time of its track), own mapping rate (announced
cells up to tj x 0.512 m3 / moving time), the estimated transform common <- own (coop_team "joined") and the true one
world <- own (coop_team "world_frame"), and its LIO track (own frame) over the whole run.
"""
import json, math, struct, sys

PLATFORM = {"robot1": "scout", "robot2": "anymal_c", "robot3": "drone"}


def mat_yaw(yaw, t):
    c, s = math.cos(yaw), math.sin(yaw)
    return [[c, -s, 0, t[0]], [s, c, 0, t[1]], [0, 0, 1, t[2]], [0, 0, 0, 1]]


def main(d, out):
    est, true_, tj = {}, {}, 0.0
    for l in open(d + "/coop_team.jsonl"):
        e = json.loads(l)
        if e.get("event") == "joined" and e.get("common_from_own") and e["robot"] not in est:
            est[e["robot"]] = e["common_from_own"]
            tj = max(tj, e["stamp_s"])
        if e.get("event") == "world_frame" and e["robot"] not in true_:
            true_[e["robot"]] = mat_yaw(e["yaw"], e["t"])
    robots = sorted(est)
    if len(robots) < 3 or any(r not in true_ for r in robots):
        sys.exit("prep: fewer than 3 joined robots or a missing world_frame in " + d)
    tj += 1.0
    track = {r: [] for r in robots}
    for l in open(d + "/gt_lio_diag.jsonl"):
        if not l.strip().endswith("}"):
            continue
        x = json.loads(l)
        for r in robots:
            if r in x.get("lio", {}):
                track[r].append((x["t"],) + tuple(x["lio"][r][:3]))
    o = open(out, "w")
    o.write("tj %.3f\n" % tj)
    for r in robots:
        tr = track[r]
        if not tr:
            sys.exit("prep: no LIO track of " + r)
        path = mv = 0.0
        for a, b in zip(tr, tr[1:]):
            if b[0] > tj:
                break
            dt = b[0] - a[0]
            e = math.dist(a[1:], b[1:])
            path += e
            if dt > 0 and e > 0.05 * dt:
                mv += dt
        speed, src = None, "track"
        try:
            for l in open("%s/coop_status_%s.jsonl" % (d, r)):
                e = json.loads(l)
                if e.get("stamp_s", 1e9) <= tj and e.get("speed_achieved") is not None:
                    speed = float(e["speed_achieved"])
            if speed is not None:
                src = "announced"
        except FileNotFoundError:
            pass
        if speed is None:
            speed = path / max(mv, 1.0)
        n = 0
        with open("%s/coop_known_%s.bin" % (d, r), "rb") as f:
            while True:
                h = f.read(12)
                if len(h) < 12:
                    break
                t, k = struct.unpack("<dI", h)
                if len(f.read(16 * k)) < 16 * k:
                    break
                if t <= tj:
                    n += k
        rate = n * 0.512 / max(mv, 1.0)
        o.write("robot %s %s %.4f %.4f %s\n" % (r, PLATFORM[r], speed, rate, src))
        o.write("Test %s %s\n" % (r, " ".join("%.9f" % v for row in est[r] for v in row)))
        o.write("Ttrue %s %s\n" % (r, " ".join("%.9f" % v for row in true_[r] for v in row)))
        o.write("track %s %d\n" % (r, len(tr)))
        for p in tr:
            o.write("%.3f %.4f %.4f %.4f\n" % p)


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
