#!/usr/bin/env python3
"""SKID_MATCHER=solid (commergepp_solid.py) without scans of a run: python test_solid.py  (the Commerge++ environment).
A made-up room seen by two robots; the registration is a stand-in that knows the truth, so only the path is tested."""
import io
import json
import os
import struct
import sys

os.environ.update(SKID_COMMERGEPP_GUIDED="on", SKID_CROSS_LEVEL_GATE="on", SKIDPP_COMMERGEPP_CROSSES="on",
                  SKID_MEET_DIRECT="on", SKID_MEET_MATE_REGISTER="on")
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np

import commergepp_solid
import commergepp_worker as cw

inv = np.linalg.inv
HERE = os.path.dirname(os.path.abspath(__file__))
rng = np.random.default_rng(0)


def yaw(a, t):
    T = np.eye(4)
    T[:2, :2], T[:3, 3] = [[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]], t
    return T


def payload(k, T):
    from scipy.spatial.transform import Rotation
    v = np.r_[Rotation.from_matrix(T[:3, :3]).as_rotvec(), T[:3, 3], 0, 0, 0].astype("<f4").tobytes()
    out = b""
    while True:
        b, k = k & 0x7F, k >> 7
        out += bytes([b | (0x80 if k else 0)])
        if not k:
            return out + v + b"\x03\x00"


W = np.vstack([np.c_[rng.uniform(-30, 30, 9000), rng.choice([-12.0, 12.0], 9000), rng.uniform(0, 6, 9000)],
               np.c_[rng.choice([-30.0, 30.0], 5000), rng.uniform(-12, 12, 5000), rng.uniform(0, 6, 5000)],
               np.c_[rng.uniform(-30, 30, 9000), rng.uniform(-12, 12, 9000), rng.normal(0, .02, 9000)]])
FRAME = {0: np.eye(4), 1: yaw(0.7, [5.0, -3.0, 0.4])}      # world <- each robot's own map frame


def world(robot, k):
    return yaw(0.05 * robot, [-20 + 1.0 * k, 1.0 * robot, 1.0])


def scan(robot, k):
    T = inv(world(robot, k))
    return (W @ T[:3, :3].T + T[:3, 3]).astype(np.float32)


class Kiss:
    """the true transform between the two clouds' keyframes, found by which keyframes they were made of"""
    calls, wrong = 0, False
    now = None

    def __call__(self, A, B):
        Kiss.calls += 1
        a, b = Kiss.now
        T = inv(world(0, a)) @ world(1, b)
        return True, T @ yaw(0, [9.0, 0, 0]) if Kiss.wrong else T


def run(n, wrong=False, missing=False, meet=False, vary=True):
    Kiss.calls, Kiss.wrong = 0, wrong
    os.environ["SKID_MATCHER"] = "inlier"
    out = io.StringIO()
    w = cw.Worker(os.path.join(HERE, "commergepp_inlier.yaml"), ["robot1", "robot2"], out)
    w.solid = commergepp_solid.Solid(w, kiss=Kiss())
    one = w.solid.one

    def noted(pair, SA, SB, a0, b0):
        Kiss.now = (a0, b0)
        return one(pair, SA, SB, a0, b0)
    w.solid.one = noted
    read = 0

    def serve():
        nonlocal read
        while True:
            text = out.getvalue()[read:]
            read += len(text)
            asked = [e for e in map(json.loads, text.splitlines()) if e["event"] == "scans_wanted"]
            if not asked:
                return
            for e in asked:
                for r, k in e["scans"]:
                    i = int(r[-1]) - 1
                    w.scan(i, k, None if missing and i == 1 else scan(i, k))
    for k in range(n):
        for r in (0, 1):
            v = np.zeros(40)
            v[(k // 2) % 40 if vary else 3] = 1.0
            v += 0.01
            w.solid.descriptor(w.names[r], k, v.astype(np.float32))
            w.keyframe(r, float(k) + 0.1 * r, payload(k, inv(FRAME[r]) @ world(r, k)))
            serve()
    if meet:
        w.proximity(1, float(n), 1)
        serve()
    return [json.loads(x) for x in out.getvalue().splitlines()], w


def test_path():
    E, w = run(45)
    P, C = [e for e in E if e["event"] == "solid_proposal"], [e for e in E if e["event"] == "cross"]
    assert P and C and all(e["source"] == "solid" for e in C), (len(P), len(C))
    H = inv(FRAME[0]) @ FRAME[1]
    for e in C:
        D = inv(H) @ np.array(e["X_target"]) @ np.array(e["T"]) @ inv(np.array(e["X_source"]))
        assert np.linalg.norm(D[:3, 3]) < 0.3, D
    assert any(e["event"] == "join" for e in E)
    assert not any(e["event"] in ("region", "guided_error", "error") for e in E)


def test_wrong_registration_is_not_kept():
    E, _ = run(45, wrong=True)
    C = [e for e in E if e["event"] == "cross"]
    H = inv(FRAME[0]) @ FRAME[1]
    for e in C:       # only what the dense check itself brought back to the truth may be here
        D = inv(H) @ np.array(e["X_target"]) @ np.array(e["T"]) @ inv(np.array(e["X_source"]))
        assert np.linalg.norm(D[:3, 3]) < 0.3, D


def test_missing_scans():
    E, w = run(45, missing=True)
    P = [e for e in E if e["event"] == "solid_proposal"]
    assert P and all(not e["passed_fit"] and e["scans_missing"] for e in P) and Kiss.calls == 0
    assert not w.guided.checks and not w.solid.busy


def test_a_scan_is_asked_for_once():
    E, _ = run(45)
    asked = [tuple(q) for e in E if e["event"] == "scans_wanted" for q in e["scans"]]
    assert asked and len(asked) == len(set(asked)), len(asked) - len(set(asked))


def test_standing_robots_do_not_repeat():
    s = commergepp_solid.Solid.__new__(commergepp_solid.Solid)
    s.p, s.busy, s.tried, made = commergepp_solid.Params(), set(), {}, []
    side = type("S", (), {})
    a, b = side(), side()
    a.X, b.X = {k: yaw(0, [0.01 * k, 0, 0]) for k in range(9)}, {k: yaw(0, [3 + 0.01 * k, 0, 0]) for k in range(9)}
    b.X[9] = yaw(0, [6.0, 0, 0])
    s.w = type("W", (), dict(srv=type("V", (), dict(side={"a": a, "b": b}, graph=type("G", (), dict(joined={"a"}, pose=lambda self, k: (a if k[0] == "a" else b).X[k[1]]))())), id={"a": "robot1", "b": "robot2"}))
    s.around, s.register = lambda r, k: [k], lambda pair, sets, now, then: (made.append(sets), s.busy.clear())
    for k in range(9):
        s.propose("a", "b", k, k, 0.0)
    assert len(made) == 1
    s.propose("a", "b", 8, 9, 0.0)
    assert len(made) == 2
    b.X[10] = yaw(0, [9.0, 0, 0])
    s.w.srv.graph.joined = {"a", "b"}         # in one map: 3 m on is not enough any more, 20 m is
    s.propose("a", "b", 8, 10, 0.0)
    assert len(made) == 2
    a.X[11], b.X[11], b.X[12] = yaw(0, [20.0, 0, 0]), yaw(0, [23.0, 0, 0]), yaw(0, [60.0, 0, 0])
    s.propose("a", "b", 11, 12, 0.0)          # the map puts them 40 m apart
    assert len(made) == 2
    s.propose("a", "b", 11, 11, 0.0)
    assert len(made) == 3


def test_dropped_proposals_are_counted_not_listed():
    s = commergepp_solid.Solid.__new__(commergepp_solid.Solid)
    s.p, s.busy, s.tried, s.dropped, made, said = commergepp_solid.Params(), set(), {}, {}, [], []
    side = type("S", (), dict(X={k: yaw(0, [3.0 * k, 0, 0]) for k in range(400)}))
    near = type("N", (), dict(level=None, old=set(), close=lambda self, r, s, now: self.level, recent=lambda self, r, k: k not in self.old))()
    s.w = type("W", (), dict(near=near, srv=type("V", (), dict(side={"a": side, "b": side}, graph=type("G", (), dict(joined={"a"}))())),
                             id={"a": "robot1", "b": "robot2"}, say=lambda self, event, **f: said.append(dict(f, event=event))))()
    s.around, s.register = lambda r, k: [k], lambda pair, sets, now, then: (made.append(sets), s.busy.clear())
    for k in range(130):
        s.propose("a", "b", k, k, float(k))
    assert not made and not s.tried and [e["stamp"] for e in said] == [0.0, 60.0, 120.0]
    assert said[-1] == dict(event="proposal_dropped", stamp=120.0, target_robot_id="robot1", source_robot_id="robot2",
                            since=0.0, not_close=121, old_keyframes=0)
    near.level, near.old = -40.0, {200}
    s.propose("a", "b", 200, 200, 200.0)
    assert not made and said[-1]["not_close"] == 130 and said[-1]["old_keyframes"] == 1
    s.propose("a", "b", 201, 201, 201.0)
    assert len(made) == 1 and len(said) == 4


def test_meeting():
    E, _ = run(20, meet=True)            # fewer keyframes than SOLiD's search needs: only the meeting registers
    end = [e for e in E if e["event"] == "meet_proximity"]
    assert len(end) == 1 and end[0]["result"] == "done" and end[0]["passed_dense"] > 0, end


def test_search():
    p = commergepp_solid.Params()
    p.knn = 3
    e = np.eye(4)
    assert commergepp_solid.search(e[0], e[[1, 0]], e[[0]], p) is None              # no more than knn keyframes held
    assert commergepp_solid.search(e[0], e[[1, 0, 2]], e[[0]], p) == 1
    assert commergepp_solid.search(e[0], e[[1, 2, 3]], e[[0]], p) is None           # nothing similar enough
    near = np.array([[.9, np.sqrt(1 - .81), 0, 0]])
    assert commergepp_solid.search(e[0], near, e[[0, 1, 2]], p) == 0
    assert commergepp_solid.search(e[0], near, e[[0, 0, 0]], p) is None             # the robot's own ones take the places


if __name__ == "__main__":
    for name, f in list(globals().items()):
        if name.startswith("test_"):
            f()
            print("ok", name)
