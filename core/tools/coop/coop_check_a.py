#!/usr/bin/env python3
"""Check A summary: coop_replay outputs of the stored runs against Coauthor Manager's offline test (feas3x.py +
var.py "CBBA 15+share"), and the three terrain sources (raw / layer / coarse, and layer without tracks).

  coop_check_a.py <runs.txt> <ours dir> <ref dir>
runs.txt: "<name> <run dir>" lines; ours/<name>.json from coop_replay; ref/<name>.json the offline reference.
Fails (exit 1) on a missing or empty input.
"""
import json, math, statistics as st, sys

RB = ["robot1", "robot2", "robot3"]
NAME = {"robot1": "Scout", "robot2": "ANYmal", "robot3": "drone"}


def med(v):
    v = [x for x in v if x is not None and not (isinstance(x, float) and math.isnan(x))]
    return round(st.median(v), 2) if v else None


def pct(v, q):
    v = sorted(x for x in v if x is not None)
    return round(v[min(len(v) - 1, int(q * len(v)))], 2) if v else None


def fin(x):
    return x is not None and math.isfinite(x)


def main(runs, ours, ref):
    names = [l.split()[0] for l in open(runs) if l.strip()]
    O, F = {}, {}
    for n in names:
        try:
            O[n] = json.load(open(f"{ours}/{n}.json"))
            F[n] = json.load(open(f"{ref}/{n}.json"))
        except (OSError, ValueError) as e:
            sys.exit(f"missing or bad input for {n}: {e}")
        if not O[n]["modes"]["layer"]["robots"]["robot1"].get("regions") and not F[n]["regions"]:
            print(f"WARNING {n}: no regions in either")
    print(f"runs {len(names)}")
    # ---- 1. against the offline test (mode layer = what the robots will run) ----
    rows = []
    for n in names:
        o, f = O[n]["modes"]["layer"], F[n]
        mine = [(r, i, g["c"]) for r in RB for i, g in enumerate(o["robots"][r]["regions"])]
        refc = [v["c"] for v in f["regions"].values()]
        cov = sum(any(math.dist(c, m[2]) <= 15 for m in mine) for c in refc) / max(1, len(refc))
        rcov = sum(any(math.dist(m[2], c) <= 15 for c in refc) for m in mine) / max(1, len(mine))
        first = {}
        for r in RB:
            p = o["robots"][r]["path"]
            pr = f["p"][r]
            a = o["robots"][r]["regions"][p[0]]["c"] if p else None
            b = f["regions"][pr[0]]["c"] if pr else None
            first[r] = math.dist(a, b) if a and b else None
        any_s = None
        p2 = o["robots"]["robot2"]["path"]
        if p2:
            any_s = o["robots"]["robot2"]["regions"][p2[0]]["way"] / O[n]["robots"]["robot2"]["speed"]
        rows.append(dict(n=n, nref=len(refc), nours={r: len(o["robots"][r]["regions"]) for r in RB}, cov=cov, rcov=rcov,
                         first=first, gap=o["gap"], gap_ref=f["judge"]["gap"], any=any_s, any_ref=f["judge"]["any"],
                         v180=o["v180"], v300=o["v300"], r180=f["judge"]["v180"], r300=f["judge"]["v300"],
                         o180=f["old"]["v180"], o300=f["old"]["v300"], lifted=o["robots"]["robot2"]["lifted"],
                         empty=[NAME[r] for r in RB if not o["robots"][r]["path"]], check=o["cbba_check"]))
    print("\n== A vs offline (mode layer; offline = feas3x + var.py CBBA 15+share) ==")
    print("regions offline (team list) median", med([x["nref"] for x in rows]),
          "| ours per robot median", {NAME[r]: med([x["nours"][r] for x in rows]) for r in RB})
    print("offline regions with one of ours within 15 m: median", med([x["cov"] for x in rows]),
          "p10", pct([x["cov"] for x in rows], .1), "| ours with an offline one within 15 m: median", med([x["rcov"] for x in rows]))
    for r in RB:
        d = [x["first"][r] for x in rows if x["first"][r] is not None]
        print(f"first region {NAME[r]:6}: same place (<=15 m) in {sum(v <= 15 for v in d)}/{len(d)}, distance median {med(d)} m")
    print("gap between first targets: ours median", med([x["gap"] for x in rows if fin(x["gap"])]), "offline", med([x["gap_ref"] for x in rows]),
          "| ours < 15 m in", sum(1 for x in rows if fin(x["gap"]) and x["gap"] < 15))
    print("ANYmal first arrival s: ours median", med([x["any"] for x in rows]), "offline", med([x["any_ref"] for x in rows]),
          "| limit lifted in", sum(x["lifted"] for x in rows), "| robots without a region:", sum(len(x["empty"]) for x in rows),
          [(x["n"], x["empty"]) for x in rows if x["empty"]])
    for k, a, b, c in (("v180", "v180", "r180", "o180"), ("v300", "v300", "r300", "o300")):
        print(f"{k}: ours median {med([x[a] for x in rows])}, offline CBBA {med([x[b] for x in rows])}, offline old rule {med([x[c] for x in rows])}"
              f" | ours/offline median {med([x[a] / max(x[b], 1) for x in rows])}")
    print("CBBA checks not ok:", [(x["n"], x["check"]) for x in rows if x["check"] != "ok"])
    # ---- 2. terrain sources ----
    print("\n== terrain sources against raw (ground robots: Scout, ANYmal; drone for reference) ==")
    for mode in ("layer", "layer_true", "coarse", "layer_notrack"):
        for r in RB:
            found = lost = opened = 0
            ratio = []
            for n in names:
                for g in O[n]["modes"]["raw"]["robots"][r]["regions"]:
                    x = g["way_in"][mode][0]
                    if fin(x):
                        found += 1
                        ratio.append(x / max(g["way"], 0.4))
                    else:
                        lost += 1
                for g in O[n]["modes"][mode]["robots"][r]["regions"]:
                    if not fin(g["way_in"]["raw"][0]):
                        opened += 1
            fc = 0
            tot = 0
            for n in names:
                a, b = O[n]["modes"]["raw"]["robots"][r], O[n]["modes"][mode]["robots"][r]
                if a["path"] and b["path"]:
                    tot += 1
                    fc += math.dist(a["regions"][a["path"][0]]["c"], b["regions"][b["path"][0]]["c"]) > 15
            print(f"{mode:13} {NAME[r]:6} ways to raw regions found {found} lost {lost}; wrongly opened {opened};"
                  f" length ratio median {med(ratio)} p90 {pct(ratio, .9)}; first region moved >15 m in {fc}/{tot}")
        v = [(O[n]["modes"][mode]["v180"] / max(O[n]["modes"]["raw"]["v180"], 1), O[n]["modes"][mode]["v300"] / max(O[n]["modes"]["raw"]["v300"], 1)) for n in names]
        print(f"{mode:13} team v180 / raw median {med([a for a, _ in v])} (min {round(min(a for a, _ in v), 2)}), v300 / raw median {med([b for _, b in v])} (min {round(min(b for _, b in v), 2)})")
    for mode in ("raw", "layer", "coarse"):
        c = m = t = 0
        for n in names:
            for r in ("robot1", "robot2"):
                for g in O[n]["modes"][mode]["robots"][r]["regions"]:
                    t += 1
                    c += g["coarse"]  # beyond near_region_m from the region
                    m += g["mate_terrain"]
        print(f"{mode:6} ground robots' ways: {t}, crossing coarse ground more than 10 m before the region {c}, crossing teammates' terrain cells {m}")
    # ---- 3. bytes and time ----
    print("\n== bytes (per robot, medians over runs) ==")
    for r in RB:
        R = [O[n]["robots"][r] for n in names]
        print(f"{NAME[r]:6} terrain cells at merge {med([x['terrain_cells_tj'] for x in R])}, whole layer at merge {med([x['terrain_bytes_full_tj'] / 1e3 for x in R])} kB,"
              f" sent by merge (2 s updates) {med([x['terrain_bytes_sent_tj'] / 1e3 for x in R])} kB, whole run {med([x['terrain_bytes_run'] / 1e3 for x in R])} kB"
              f" | coop_known whole run {med([x['known_bytes_run'] / 1e6 for x in R])} MB | layer update {med([x['terrain_update_ms_mean'] for x in R])} ms")
    team = [sum(O[n]["robots"][r]["terrain_bytes_full_tj"] for r in RB) / 1e3 for n in names]
    teamrun = [sum(O[n]["robots"][r]["terrain_bytes_run"] for r in RB) / 1e3 for n in names]
    kr = [sum(O[n]["robots"][r]["known_bytes_run"] for r in RB) / 1e6 for n in names]
    print(f"team: whole layers at merge median {med(team)} kB (max {round(max(team), 1)}); terrain over the run {med(teamrun)} kB (max {round(max(teamrun), 1)}); coop_known over the run {med(kr)} MB")
    print("merge error (teammate position, estimated vs true transform) median", med([e for n in names for e in O[n]["merge_err_m"]]),
          "p90", pct([e for n in names for e in O[n]["merge_err_m"]], .9), "m")
    print("\n== time per round (mode layer, ms) ==")
    for r in RB:
        t = [sum(O[n]["modes"]["layer"]["robots"][r]["plan_ms"]) for n in names]
        g = [O[n]["modes"]["layer"]["robots"][r]["plan_ms"][4] for n in names]
        print(f"{NAME[r]:6} plan median {med(t)} max {round(max(t))} (gain rays median {med(g)})")
    c = [O[n]["modes"]["layer"]["cbba_ms"] for n in names]
    print("CBBA, 3 agents, 30 s simulated, all messages: median", med(c), "ms; settled after median",
          med([O[n]["modes"]["layer"]["cbba_settle_s"] for n in names]), "s simulated")


if __name__ == "__main__":
    main(*sys.argv[1:4])
