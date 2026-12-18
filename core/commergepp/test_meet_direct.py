#!/usr/bin/env python3
"""SKID_MEET_DIRECT (commergepp_meet.py) on a synthetic meeting: the trigger (both standing near the anchor, levels
recent), the anchor cut (last 20 m of path, every 5 m, standing keyframes one place), and the re-arm after a robot
moved 2 m. Plain asserts, numpy only. Run: python3 core/commergepp/test_meet_direct.py"""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import commergepp_meet as M   # noqa: E402


def track(drive_m=40.0, step=1.0, stand=15):
    """A robot that drives drive_m along x in 1 m keyframes, then stands for ``stand`` keyframes (2 cm jitter)."""
    P = [[x, 0.0, 0.0] for x in np.arange(0.0, drive_m + 1e-9, step)]
    rng = np.random.default_rng(0)
    P += [[drive_m + rng.normal(0, 0.01), rng.normal(0, 0.01), 0.0] for _ in range(stand)]
    P = np.array(P)
    return list(range(100, 100 + len(P))), P


def test_anchor_cut_last_20_m_every_5_m():
    keys, P = track()
    p = M.Params()
    out = M.anchors(keys, P, p)
    assert len(out) == 5, out
    xs = [P[keys.index(a)][0] for a, _ in out]
    # newest first: the standing place (40 m, its first keyframe kept by the thinning or the newest), then 35 .. 20
    assert abs(xs[0] - 40.0) < 0.05 and [round(x) for x in xs[1:]] == [35, 30, 25, 20], xs
    for a, ks in out:            # an anchor's keyframes lie within half_m of path of it, and include it
        assert a in ks and all(abs(P[keys.index(k)][0] - P[keys.index(a)][0]) <= p.half_m + 0.05 for k in ks)
    used = {k for _, ks in out for k in ks}
    assert min(P[keys.index(k)][0] for k in used) >= 15.0 - 1e-6       # nothing older than 20 m (+ half_m) of path
    standing = [k for k in keys if P[keys.index(k)][0] > 39.9]
    assert sum(k in used for k in standing) <= 2                    # the standing keyframes are one place (+ newest)


def test_short_track_gives_fewer_anchors():
    keys, P = track(drive_m=6.0, stand=5)
    out = M.anchors(keys, P, M.Params())
    assert 1 <= len(out) <= 2


def test_trigger_needs_both_standing_near_p_and_recent_levels():
    t = M.Trigger(M.Params())
    pr, ps = np.zeros(3), np.array([1.0, 0, 0])
    near = (100.0, -35.0)
    assert not t.check("ab", 100.0, (True, False), (near, near), pr, ps)          # one still moving
    assert not t.check("ab", 100.0, (True, True), (near, (100.0, -55.0)), pr, ps)  # one far from P
    assert not t.check("ab", 100.0, (True, True), (near, (85.0, -35.0)), pr, ps)   # a level 15 s old
    assert not t.check("ab", 100.0, (True, True), (near, None), pr, ps)            # no level yet
    assert t.check("ab", 100.0, (True, True), (near, near), pr, ps)                # fires
    assert not t.check("ab", 101.0, (True, True), (near, near), pr, ps)            # once per episode


def test_rearm_after_two_metres():
    t = M.Trigger(M.Params())
    pr, ps, near = np.zeros(3), np.array([1.0, 0, 0]), (100.0, -35.0)
    assert t.check("ab", 100.0, (True, True), (near, near), pr, ps)
    assert not t.check("ab", 110.0, (True, True), (near, near), pr + [1.5, 0, 0], ps)   # 1.5 m: same episode
    assert t.check("ab", 120.0, (True, True), ((120.0, -35.0), (120.0, -35.0)), pr + [2.5, 0, 0], ps)  # moved: new one
    assert t.check("cd", 120.0, (True, True), ((120.0, -35.0), (120.0, -35.0)), pr, ps)  # pairs are separate


def test_level_from_env():
    os.environ["SKID_ARRIVAL_DBM"] = "-45"

    class W:
        pass
    m = M.Meet(W(), M.Params())
    assert m.p.level_dbm == -45.0
    m.note_level("a", 10.0, -50.0)
    m.note_level("a", 10.0, -40.0)          # same stamp, stronger anchor: kept
    m.note_level("a", 9.0, -30.0)           # older: ignored
    assert m.level["a"] == (10.0, -40.0)
    del os.environ["SKID_ARRIVAL_DBM"]


def test_episode_registers_anchors_and_hands_candidates_to_the_dense_check():
    """Meet.step with a fake server / guided module: one registration per anchor of the source robot against the
    target's recent keyframes at its newest one; those passing the fit go to guided.ask as one "candidates" check
    tagged meet_direct; nothing enters the pool directly."""
    from types import SimpleNamespace as NS
    ka, PA = track()
    kb, PB = track(drive_m=30.0)
    kb = [k + 1000 for k in kb]
    T = lambda q: np.r_[np.c_[np.eye(3), q], [[0, 0, 0, 1]]]
    mk = lambda ks, P: NS(keys=ks, X={k: T(q) for k, q in zip(ks, P)})
    calls, asked, said = [], [], []

    class Srv:
        threshold = 0.08
        side = {"a": mk(ka, PA), "b": mk(kb, PB)}
        pairs = {("a", "b"): NS()}
        graph = NS(joined={"a"})

        def _register(self, pair, SA, SB, a0, b0):
            calls.append((list(SA), list(SB), a0, b0))
            return NS(a=a0, b=b0, score=0.5 if len(calls) % 2 else 0.01), (len(SA), len(SB))

        def _hypothesis(self, c):
            raise AssertionError("not before the dense check")

    class G:
        next_id, checks = 1, {}

        def distinct(self, r, ks):
            return ks[:10]

        def ask(self, check, stage, now):
            asked.append((stage, check))

    w = NS(srv=Srv(), id={"a": "robot1", "b": "robot2"}, guided=G(), say=lambda e, **f: said.append((e, f)),
           standing_any=lambda side_: True)
    m = M.Meet(w, M.Params())
    m.note_level("a", 99.0, -35.0)
    m.note_level("b", 99.0, -36.0)
    m.step(100.0)
    assert len(calls) == 5
    assert all(a0 == SA[-1] == ka[-1] for SA, _, a0, _ in calls)     # target registered at its newest keyframe
    assert [b0 for *_, b0 in calls][0] == kb[-1]                      # first anchor = the source's standing place
    assert len(asked) == 1 and asked[0][0] == "candidates"
    check = asked[0][1]
    assert check["source"] == "meet_direct" and len(check["anchors"]) == 3      # fits 0.5 / 0.01 alternate: 3 pass
    m.step(101.0)
    assert len(calls) == 5                                            # one episode until a robot moves


if __name__ == "__main__":
    for name, f in sorted(globals().items()):
        if name.startswith("test_"):
            f()
            print("ok", name)
