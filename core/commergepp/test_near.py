#!/usr/bin/env python3
"""SKID_JOIN_CLOSE (commergepp_near.py): python test_near.py"""
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np

import commergepp_near as cn

L1 = -28.1


def pose(x, y=0.0):
    T = np.eye(4)
    T[:2, 3] = x, y
    return T


class C:
    ra, rb = "a", "b"

    def __init__(self, a, b, H):
        self.a, self.b, self.H = a, b, np.asarray(H)


def near(n=30, step=1.0):
    side = lambda: type("S", (), dict(X={k: pose(step * k) for k in range(n)}, keys=list(range(n))))()
    w = type("W", (), dict(names="abc", srv=type("V", (), dict(side={"a": side(), "b": side(), "c": side()}))()))()
    return cn.Near(w)


def feed(q, dbm, t0=0.0, n=8, mate="b"):
    for i in range(n):
        q.sample(mate, t0 + i, dbm, L1)
    return t0 + n - 1


def test_close_needs_level_and_hold():
    q = near()
    t = feed(q, -40, n=3)
    assert q.close("a", "b", t) is None                 # 2 s so far
    t = feed(q, -40, t0=3)
    assert q.close("a", "b", t) == -40 and q.close("b", "a", t) == -40
    assert q.close("b", "c", t) is None                 # two teammates: no level here
    assert q.close("a", "b", t + 4) is None             # too old
    t = feed(q, L1 - 20 * math.log10(29), t0=t + 1)
    assert q.close("a", "b", t) is not None             # 29 m in the open
    t = feed(q, L1 - 20 * math.log10(31), t0=t + 1)
    assert q.close("a", "b", t) is None


def test_far_place_is_refused():
    q = near()
    t = feed(q, -47)
    assert q.check(C(29, 29, pose(5)), t)[0]            # 5 m apart now
    assert q.check(C(29, 29, pose(0.1)), t)[0]          # nearer than the level suggests: no contradiction
    ok, note = q.check(C(29, 29, pose(110)), t)
    assert not ok and note["reason"] == "further_than_level", note


def test_bound_follows_the_measured_level():
    q = near()
    t = feed(q, L1 - 20 * math.log10(12))               # 12 m in the open
    assert not q.check(C(29, 29, pose(28)), t)[0]       # within near_m, still too far for this level
    assert q.check(C(29, 29, pose(14)), t)[0]
    q = near()
    t = feed(q, L1 - 20 * math.log10(28))
    assert q.check(C(29, 29, pose(28)), t)[0]


def test_now_not_the_keyframes():
    q = near()
    t = feed(q, -47)
    q.w.srv.side["b"].X[29] = pose(28.0, 120.0)         # b has gone on: far from a now, near at the keyframes
    assert not q.check(C(20, 20, pose(0)), t)[0]


def test_old_keyframes():
    q = near()
    t = feed(q, -40)
    assert q.check(C(10, 12, pose(3)), t)[0]
    assert q.check(C(3, 29, pose(3)), t)[1]["reason"] == "old_keyframes"


def test_far_robots_do_not_count():
    q = near()
    t = feed(q, L1 - 20 * math.log10(100))
    assert q.check(C(29, 29, pose(3)), t) == (False, dict(reason="not_close"))


def test_attempt_level_is_kept():
    q = near()
    c = C(29, 29, pose(3))
    t = feed(q, -40)
    c.near_dbm = q.close("a", "b", t)
    assert q.check(c, t + 20)[0]                        # the scans came 20 s later


if __name__ == "__main__":
    for name, f in list(globals().items()):
        if name.startswith("test_"):
            f()
            print("ok", name)
