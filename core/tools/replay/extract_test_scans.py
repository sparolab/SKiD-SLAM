"""Cut the keyframe scans of core/test/data/dnyg2d_scans.kfdump from an exploration run (anchor_run_dNyG2D).

    python3 extract_test_scans.py RUN_DIR OUT.kfdump

Picks one keyframe pair of robot1 and robot2 at the same place (< 1.5 m in GT) and three pairs > 50 m apart, and
writes those keyframes as kfdump records whose pose is the GT-placed world pose of the sensor (each robot's local map
placed in the world by GT * inverse odometry at its first record with both, SE(2) + z offset, as skid_replay and
the exploration framework's summarize.py do), so that a test gets the reference T_a_b = inv(T_w_a) T_w_b. Tokens/keypoints dropped.
Record order: near pair (a, b), then the far pairs (a, b) x 3."""
import json
import math
import struct
import sys

import numpy as np

MAGIC = 0x3144464B


def records(path):
    with open(path, "rb") as f:
        while True:
            head = f.read(4 + 8 + 8 + 8 + 128 + 128 + 4)
            if len(head) < 288:
                return
            magic, kid, stamp, epoch = struct.unpack_from("<IQdQ", head)
            assert magic == MAGIC
            T = np.array(struct.unpack_from("<16d", head, 28)).reshape(4, 4)
            G = head[156:284]
            K = struct.unpack_from("<I", head, 284)[0]
            f.seek(K * 8 + K * 24, 1)
            n = f.read(4)
            if len(n) < 4:
                return
            N = struct.unpack("<I", n)[0]
            pts = f.read(N * 12)
            if len(pts) < N * 12:
                return
            yield dict(id=kid, stamp=stamp, epoch=epoch, T=T, G=G, N=N, pts=pts)


def origins(path, robots):
    out = {}
    for line in open(path):
        try:
            r = json.loads(line)
        except ValueError:
            continue
        for rb in robots:
            if rb in out or rb not in r.get("gt", {}) or rb not in r.get("lio", {}):
                continue
            g, l = r["gt"][rb], r["lio"][rb]
            yaw = math.radians(g[5] - l[5])
            c, s = math.cos(yaw), math.sin(yaw)
            W = np.eye(4)
            W[:2, :2] = [[c, -s], [s, c]]
            W[0, 3] = g[0] - (c * l[0] - s * l[1])
            W[1, 3] = g[1] - (s * l[0] + c * l[1])
            W[2, 3] = g[2] - l[2]
            out[rb] = W
        if len(out) == len(robots):
            return out
    raise RuntimeError("no GT + odometry for all robots")


def main():
    run, out = sys.argv[1], sys.argv[2]
    W = origins(run + "/gt_lio_diag.jsonl", ["robot1", "robot2"])
    kf = {r: [dict(k, Tw=W[r] @ k["T"]) for k in records("%s/keyframes/%s.kfdump" % (run, r))] for r in W}
    # thin to every 5th keyframe for the search
    A, B = kf["robot1"][::5], kf["robot2"][::5]
    PA = np.array([k["Tw"][:2, 3] for k in A])
    PB = np.array([k["Tw"][:2, 3] for k in B])
    D = np.linalg.norm(PA[:, None] - PB[None], axis=2)
    i, j = np.unravel_index(np.argmin(D), D.shape)
    assert D[i, j] < 1.5, D[i, j]
    pairs = [(A[i], B[j], D[i, j])]
    far = np.argwhere(D > 50.0)
    rng = np.random.default_rng(3)
    for a, b in far[rng.choice(len(far), 3, replace=False)]:
        pairs.append((A[a], B[b], D[a, b]))
    with open(out, "wb") as f:
        for a, b, d in pairs:
            print("pair: robot1 %d - robot2 %d, %.1f m apart, %d / %d points" % (a["id"], b["id"], d, a["N"], b["N"]))
            for k in (a, b):
                f.write(struct.pack("<IQdQ", MAGIC, k["id"], k["stamp"], k["epoch"]))
                f.write(struct.pack("<16d", *k["Tw"].reshape(-1)))
                f.write(k["G"])
                f.write(struct.pack("<I", 0))
                f.write(struct.pack("<I", k["N"]))
                f.write(k["pts"])


if __name__ == "__main__":
    main()
