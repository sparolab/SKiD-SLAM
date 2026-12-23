#!/usr/bin/env python3
"""meet_replay / coop_replay prep from a SKiD-SLAM++ run (skid_merge + coop_node), where coop_replay_prep.py needs the
coop_team.jsonl of the exploration framework.

  meet_replay_prep_skid.py <run dir> <out.txt>

- tj: robot1's "team" event with every mate (coop_cbba_robot1.jsonl), i.e. the start of meeting 0.
- Test (common = robot1's frame <- own): robot1's skid_merge "frames" at tj (fusion_robot1.jsonl, [x y z roll pitch yaw]).
- Ttrue (world <- own): the robot's GT body pose at its own odometry origin, the source_stamp of its "Pose reference
  initialized" rosout line (<robot>/map sits at the body there, level, GT yaw).
- speed: the last coop_status speed_achieved up to tj; rate: announced cells up to tj x 0.512 m3 / moving time.
- track: the LIO track (state_estimation, own frame) from gt_lio_diag.jsonl.
"""
import glob, json, math, re, struct, sys



def team(d):
    """robot -> platform of a run, from its scene_profile_env.txt (SKID_ROBOT_COUNT, SKID_R<n>_PLATFORM)"""
    env = dict(l.rstrip("\n").split("=", 1) for l in open(d + "/scene_profile_env.txt") if "=" in l)
    out = {}
    for n in range(1, int(env.get("SKID_ROBOT_COUNT", 3)) + 1):
        if not env.get("SKID_R%d_PLATFORM" % n):
            sys.exit("prep: no SKID_R%d_PLATFORM in %s/scene_profile_env.txt" % (n, d))
        out["robot%d" % n] = env["SKID_R%d_PLATFORM" % n]
    return out


def rpy_mat(x, y, z, r, p, w):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(w), math.sin(w)
    return [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, x],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, y],
            [-sp, cp * sr, cp * cr, z], [0, 0, 0, 1]]


def main(d, out):
    PLATFORM = team(d)
    ROBOTS = tuple(PLATFORM)
    tj = None
    for l in open(d + "/coop_cbba_robot1.jsonl"):
        e = json.loads(l)
        if e.get("event") == "team" and e["data"].get("mates") == len(ROBOTS) - 1:
            tj = e["stamp_s"]
            break
    if tj is None:
        sys.exit("prep: robot1 never had the whole team")
    frames = None
    for l in open(d + "/skid_merge/fusion_robot1.jsonl"):
        if '"event":"frames"' not in l:
            continue
        e = json.loads(l)
        if e["replay_time"] > tj + 1e-6:
            break
        frames = e["frames"]
    if not frames or any(r not in frames for r in ROBOTS):
        sys.exit("prep: no frames of the whole team at tj")
    stamps = {}
    for f in glob.glob(d + "/ros_logs/*/rosout.log"):
        for l in open(f, errors="replace"):
            m = re.search(r"Pose reference initialized robot=(robot\d) .*?epoch=1 source_stamp=([0-9.]+)", l)
            if m:
                stamps.setdefault(m.group(1), float(m.group(2)))
    gt, best, track = {}, {r: 1e9 for r in ROBOTS}, {r: [] for r in ROBOTS}
    for l in open(d + "/gt_lio_diag.jsonl"):
        if not l.strip().endswith("}"):
            continue
        x = json.loads(l)
        for r in ROBOTS:
            if r in x.get("gt", {}) and r in stamps and abs(x["t"] - stamps[r]) < best[r]:
                best[r], gt[r] = abs(x["t"] - stamps[r]), x["gt"][r]
            if r in x.get("lio", {}):
                track[r].append((x["t"],) + tuple(x["lio"][r][:3]))
    if set(gt) != set(ROBOTS):
        sys.exit("prep: no origin-time GT for " + str(set(ROBOTS) - set(gt)))
    o = open(out, "w")
    o.write("tj %.3f\n" % tj)
    for r in ROBOTS:
        tr = track[r]
        mv = 0.0
        for a, b in zip(tr, tr[1:]):
            if b[0] > tj:
                break
            dt = b[0] - a[0]
            if dt > 0 and math.dist(a[1:], b[1:]) > 0.05 * dt:
                mv += dt
        speed = None
        for l in open("%s/coop_status_%s.jsonl" % (d, r)):
            # Some ROS-side C++ status lines use bare `nan` for unavailable
            # numeric fields.  Python's JSON parser rejects that spelling;
            # the prep only needs the timestamp and achieved speed here.
            e = json.loads(l.replace(":nan", ":null").replace(":-nan", ":null"))
            if e.get("stamp_s", 1e9) <= tj and e.get("speed_achieved") is not None:
                speed = float(e["speed_achieved"])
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
        v = frames[r]
        est = rpy_mat(*v[:6])
        g = gt[r]
        true_ = rpy_mat(g[0], g[1], g[2], 0.0, 0.0, math.radians(g[5]))
        o.write("robot %s %s %.4f %.4f announced\n" % (r, PLATFORM[r], speed, rate))
        o.write("Test %s %s\n" % (r, " ".join("%.9f" % x for row in est for x in row)))
        o.write("Ttrue %s %s\n" % (r, " ".join("%.9f" % x for row in true_ for x in row)))
        o.write("track %s %d\n" % (r, len(tr)))
        for p in tr:
            o.write("%.3f %.4f %.4f %.4f\n" % p)
    print("tj %.2f origins %s" % (tj, stamps))


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
