#!/usr/bin/env python3
"""Two wrong, mutually consistent registrations of one robot pair, for inject_worker.py.

    make_injection.py RUN_DIR --pair robotA,robotB --at S --out FILE.json [--holders robotA,robotB]
                      [--min-apart 15] [--anchor 4,-12,2.8706375]

A place seen as another one that looks alike: keyframes a1 of A and b1 of B, both before --at, really at least
--min-apart m from each other, are said to be at the same spot, B's frame turned by a multiple of 10 deg; the second
registration (a2, b2, 5 to 12 m further on) follows from the same wrong frame transform, so that the two agree with
each other exactly. Chosen so that the worker's gates pass: the wrong transform is level, and in both registrations the
two keyframes are at about the same distance from the RF anchor. Among those the pair whose second registration
claims the smallest separation. Ground truth is used here to make and to measure the error, never in the replay.
How large the error is: "error_m" (A <- B transform at the keyframes) and "error_yaw_deg" in FILE.json."""
import argparse
import json
import math
import os
import struct
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import eval_frames as ef  # noqa: E402
from compose_run import records  # noqa: E402

inv = np.linalg.inv


def poses(run, robot, until):
    ids, X = [], []
    for stamp, k, raw in records(os.path.join(run, "keyframes", robot + ".kfdump")):
        if stamp >= until:
            break
        ids.append(k)
        X.append(np.array(struct.unpack_from("<16d", raw, 28)).reshape(4, 4))
    return ids, np.array(X)


def yaw_of(T):
    return math.atan2(T[1, 0], T[0, 0])


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run")
    ap.add_argument("--pair", required=True)
    ap.add_argument("--at", type=float, required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--holders")
    ap.add_argument("--min-apart", type=float, default=15.0)
    ap.add_argument("--anchor", default="4,-12,2.8706375")
    a = ap.parse_args()
    A, B = a.pair.split(",")
    anchor = np.array([float(v) for v in a.anchor.split(",")])
    W = ef.world_from_odom(a.run, (A, B))
    ia, Xa = poses(a.run, A, a.at - 1.0)
    ib, Xb = poses(a.run, B, a.at - 1.0)
    Pa, Pb = (W[A] @ Xa)[:, :3, 3], (W[B] @ Xb)[:, :3, 3]
    Da, Db = np.linalg.norm(Pa - anchor, axis=1), np.linalg.norm(Pb - anchor, axis=1)
    best = None
    for i in range(0, len(ia), 4):
        for j in np.flatnonzero((np.abs(Db - Da[i]) <= 1.0) & (np.linalg.norm(Pb - Pa[i], axis=1) >= a.min_apart))[::4]:
            for deg in range(0, 360, 10):
                y = yaw_of(Xa[i]) - yaw_of(Xb[j]) + math.radians(deg)
                H = np.eye(4)
                H[:2, :2] = [[math.cos(y), -math.sin(y)], [math.sin(y), math.cos(y)]]
                H[:3, 3] = Xa[i][:3, 3] - H[:3, :3] @ Xb[j][:3, 3]
                # B's keyframes placed in A's frame by the wrong transform, against A's
                q = Xb[:, :3, 3] @ H[:3, :3].T + H[:3, 3]
                step = np.linalg.norm(Xb[:, :3, 3] - Xb[j][:3, 3], axis=1)
                for l in np.flatnonzero((step >= 5.0) & (step <= 12.0))[::6]:
                    d = np.linalg.norm(Xa[:, :3, 3] - q[l], axis=1) + 1e3 * (np.abs(Da - Db[l]) > 1.0)
                    k = int(np.argmin(d))
                    if best is None or d[k] < best[0]:
                        best = (float(d[k]), H, (i, j), (k, l))
    if best is None or best[0] > 100:
        sys.exit("no such pair of keyframes: lower --min-apart or raise --at")
    sep, H, first, second = best
    G = ef.gt_pair(W, A, B)
    crosses, error = [], []
    for i, j in (first, second):
        crosses.append(dict(target_keyframe_id=ia[i], source_keyframe_id=ib[j], T=(inv(Xa[i]) @ H @ Xb[j]).tolist()))
        p = Xb[j][:, 3]
        error.append(float(np.linalg.norm((H @ p - G @ p)[:3])))
    out = dict(target=A, source=B, at=a.at, holders=(a.holders or a.pair).split(","), crosses=crosses, H=H.tolist(),
               error_m=error, error_yaw_deg=ef.error(G, H)[1], second_separation_m=sep,
               really_apart_m=[float(np.linalg.norm(Pa[i] - Pb[j])) for i, j in (first, second)])
    with open(a.out, "w") as f:
        json.dump(out, f, indent=1)
    print(json.dumps({k: v for k, v in out.items() if k not in ("crosses", "H")}),
          [(c["target_keyframe_id"], c["source_keyframe_id"]) for c in crosses])


if __name__ == "__main__":
    main()
