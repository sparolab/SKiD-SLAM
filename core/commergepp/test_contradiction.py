#!/usr/bin/env python3
"""SKID_CROSS_CONTRADICTION (commergepp_contradiction.py) without scans of a run: python test_contradiction.py  (the Commerge++
environment).  The scans are cast in made-up yards of boxes, so that what hides what is right."""
import io
import json
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import numpy as np

import commergepp_contradiction as cc
import commergepp_guided as cg
import commergepp_worker as cw

inv = np.linalg.inv
CONFIG = os.path.join(HERE, "commergepp_inlier.yaml")


def pose(yaw, x, y, z):
    T, a = np.eye(4), np.radians(yaw)
    T[:2, :2], T[:3, 3] = [[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]], [x, y, z]
    return T


def cast(T, boxes, low=-25, high=25, step=0.8, reach=50.0, off=0.3):
    """A scan (sensor frame) from ``T``: where the beams from ``low`` to ``high`` deg first meet the ground z = 0 or a box
    (x0, x1, y0, y1, z0, z1).  The ``off`` deg keep every beam off the border of an angle cell: there the last bit of an angle
    decides, and numpy's arctan2 gives one of two, by where the arrays lie in memory."""
    a, e = np.radians(np.meshgrid(np.arange(off, 360, step), np.arange(low + off, high, step)))
    d = np.stack([np.cos(e) * np.cos(a), np.cos(e) * np.sin(a), np.sin(e)], -1).reshape(-1, 3)
    w, p = d @ T[:3, :3].T, T[:3, 3]
    w = np.where(np.abs(w) < 1e-9, 1e-9, w)
    r = np.where(w[:, 2] < 0, -p[2] / w[:, 2], np.inf)
    for b in boxes:
        t = (np.reshape(b, (3, 2)) - p[:, None]) / w[:, :, None]
        near, far = t.min(2).max(1), t.max(2).min(1)
        r = np.minimum(r, np.where((near <= far) & (near > 0), near, np.inf))
    return d[r < reach] * r[r < reach][:, None]


YARD = [(18, 19, -20, 20, 0, 6), (-19, -18, -20, 20, 0, 6), (-18, 18, 18, 19, 0, 6), (-18, 18, -19, -18, 0, 6),   # walls
        (3, 6, 4, 6, 0, 2.5), (-9, -6, -8, -3, 0, 3), (8, 10, -9, -7, 0, 2), (-4, -3, 9, 13, 0, 3)]               # what stands in it
MAP_A, MAP_B = np.eye(4), pose(40, 5, -3, 0.4)          # world <- the map frames of the two robots
H = inv(MAP_A) @ MAP_B                                  # map A <- map B, the truth


def side(M, way, boxes=YARD, **view):
    """[(scan, pose in the map ``M``)] along the ``way`` [(yaw, x, y, z)] in the world"""
    return [(cast(pose(*w), boxes, **view), inv(M) @ pose(*w)) for w in way]


A = side(MAP_A, [(0, -2 + i, 0.5, 0.6) for i in range(4)])
B = side(MAP_B, [(90, 1.0, -6 + i, 0.9) for i in range(4)])


def share(a, b, T):
    return [(c / max(1, c + g), c + g) for c, g in cc.Contradiction().count(a, b, T)]


def test_what_a_beam_says():
    p, wall = cc.Params(), [(10, 11, -5, 5, -3, 3)]
    b = cc.Beams(cast(pose(0, 0, 0, 100), [(10, 11, -5, 5, 97, 103)]), p)
    q = np.array([[5, 0, 0], [10.3, 0, 0], [9.6, 1, 0], [20, 0, 0], [-5, 0, 0], [9.2, 0, 0], [0.8, 0, 0], [70, 0, 0]], float)
    #              seen through, there,     there,       hidden,     no beam,    in front,    too near,    too far
    assert b.look(q).tolist() == [1, -1, -1, 0, 0, 1, 0, 0], b.look(q)
    assert wall and b.look(np.zeros((0, 3))).tolist() == []
    few = cc.Beams(np.array([[10, 0.1, 0.1], [10, -0.1, 0.1], [10, 0.1, -0.1]]), p)          # beams in three cells only
    assert few.look(np.array([[5.0, 0, 0]])).tolist() == [0]
    assert cc.Beams(np.zeros((0, 3)), p).look(q).tolist() == [0] * len(q)


def test_the_same_as_written_out():
    """Beams.look() against the rule in words, point by point, also across +-180 deg and at the poles."""
    p, rng = cc.Params(), np.random.default_rng(3)
    d = np.vstack([c + 0.08 * rng.normal(size=(2000, 3)) for c in ([-1, 0, 0], [0, 0, 1], [0.6, 0.6, -0.4])])
    d /= np.linalg.norm(d, axis=1)[:, None]
    scan = d * rng.choice([9.0, 9.4, 15.0, 30.0], len(d))[:, None] * rng.uniform(0.98, 1.02, len(d))[:, None]
    q = np.vstack([d[::7] * rng.uniform(0.5, 45, len(d[::7]))[:, None], rng.uniform(-30, 30, (100, 3))])

    def cell(x):
        r = np.linalg.norm(x)
        return int(np.degrees(np.arctan2(x[1], x[0])) // 1) % 360, min(179, int((np.degrees(np.arcsin(x[2] / r)) + 90) // 1)), r
    at = {}
    for x in scan:
        a, e, r = cell(x)
        at.setdefault((a, e), []).append(r)
    want = []
    for x in q:
        a, e, r = cell(x)
        seen = [at[(a + i) % 360, e + j] for i in (-1, 0, 1) for j in (-1, 0, 1) if ((a + i) % 360, e + j) in at]
        near = p.delta_m + p.grow * r
        ends = [z for s in seen for z in s]
        if len(seen) < p.min_cells or not p.reach_m[0] < r < p.reach_m[1]:
            want.append(0)
        elif any(abs(z - r) <= near for z in ends):
            want.append(-1)
        else:
            want.append(1 if min(ends) - near > r else 0)
    got = cc.Beams(scan, p).look(q)
    assert got.tolist() == want, np.nonzero(got != np.array(want))[0]
    assert min(want.count(v) for v in (-1, 0, 1)) > 30, [want.count(v) for v in (-1, 0, 1)]


def test_a_right_one_and_wrong_ones():
    for s, n in share(A, B, H):
        assert s < 0.02 and n >= 500, (s, n)
    for move in (pose(0, 3, 0, 0), pose(0, 0, -4, 0), pose(0, 1.5, 1.5, 0), pose(180, 0, 0, 0), pose(20, 0, 0, 0)):
        assert max(s for s, _ in share(A, B, move @ H)) > 0.05, (move, share(A, B, move @ H))


def test_ground_and_what_was_not_seen_say_nothing():
    flat = [side(M, [(0, x, 0, 0.6)], []) for M, x in ((MAP_A, 0), (MAP_B, 8))]
    assert [n for _, n in share(flat[0], flat[1], H)] == [0, 0]                 # nothing but ground: nothing to compare
    low = side(MAP_A, [(0, -2 + i, 0.5, 0.6) for i in range(4)], high=2)        # A looks no higher than 2 deg
    tall = [b[:4] + (b[4], 3 * b[5]) for b in YARD]
    s, n = share(low, side(MAP_B, [(90, 1.0, -6 + i, 0.9) for i in range(4)], tall, high=60), H)[0]
    assert s < 0.02 and n > 0, (s, n)                                           # B's high points: outside A's view, not empty


def test_the_majority_of_the_scans_counts():
    q, I = np.array([[10.3, y, 0.0] for y in np.arange(-3, 3, 0.5)]), np.eye(4)
    there, past = [(cc.Beams(cast(pose(0, 0, 0, 100), [(x, x + 1, -30, 30, 90, 110)]), cc.Params()), I) for x in (10, 20)]
    c, n = cc.Contradiction(), len(q)
    for beams, want in (([there], (0, n)), ([past], (n, 0)), ([there, past, past], (n, 0)), ([there, past], (0, n)), ([], (0, 0))):
        assert c.one_way(q, I, beams) == want, (len(beams), c.one_way(q, I, beams), want)


def test_a_stray_far_return():
    """One return at an absurd distance must cost neither the answer nor the memory."""
    for far in ([3000.0, -3000.0, 1.0], [1e9, 0.0, 1.0], [1e30, 1e30, 1e30]):
        a = [(np.vstack([A[0][0], [far]]), A[0][1])] + A[1:]
        assert share(a, B, H) == share(A, B, H) and share(B, a, inv(H)) == share(B, A, inv(H)), far


def test_the_same_counts_wherever_numpy_puts_a_result():
    """The result of every arctan2 as near behind the array of its input as malloc can put it, which it does now and then.  The beams
    lie on the borders of the cells.  (Shows a difference only where numpy has the two codes, on processors with AVX-512.)"""
    class Near:
        def __getattr__(self, name):
            return getattr(np, name)

        def arctan2(self, y, x):
            n, width = len(y), y.strides[0] // y.itemsize        # width 3: columns of an (n, 3) array, 1: arrays of their own
            room = np.empty((width + 1) * n + 1)                 # 8 bytes lie between two blocks at the least
            block = room[:width * n].reshape(n, width)
            block[:, width // 2] = y
            if width > 1:
                block[:, 0], x = x, block[:, 0]
            return np.arctan2(block[:, width // 2], x, out=room[width * n + 1:])
    a = side(MAP_A, [(0, -2 + i, 0.5, 0.6) for i in range(4)], off=0)
    b = side(MAP_B, [(90, 1.0, -6 + i, 0.9) for i in range(4)], off=0)
    want = cc.Contradiction().count(a, b, H)
    cc.np = Near()
    try:
        assert cc.Contradiction().count(a, b, H) == want
    finally:
        cc.np = np


def result(failed, **more):
    return dict(dict(H=H, failed=failed, accepted=not failed), **more)


def test_what_is_decided():
    c, wrong = cc.Contradiction(), pose(0, 3, 0, 0) @ H
    q = result(["gicp_fitness"])
    c.judge(q, A, B)
    assert q["accepted"] and q["failed"] == [] and max(q["contradiction"]) < 0.02 and min(q["compared"]) >= 500, q
    q = result([], H=wrong)
    c.judge(q, A, B)
    assert not q["accepted"] and q["failed"] == ["contradiction"], q
    q = result(["gicp_fitness"], H=wrong)
    c.judge(q, A, B)
    assert not q["accepted"] and q["failed"] == ["contradiction"], q
    c.p.min_compared = 10 ** 6                       # too few points to go by: the limit on the error counts as well
    q = result(["gicp_fitness"])
    c.judge(q, A, B)
    assert not q["accepted"] and q["failed"] == ["gicp_fitness"], q
    q = result([])
    c.judge(q, A, B)
    assert q["accepted"], q
    for other in (result(["inverse_translation_error", "gicp_fitness"]), dict(accepted=False, failed=["insufficient_assembled_points"])):
        before = dict(other)                         # refused for another reason: stays refused, not looked at
        c.judge(other, A, B)
        assert other == before


def dense(a, b, T, check):
    """Guided.judged() on two sides"""
    g = cg.Guided.__new__(cg.Guided)
    S = {r: type("Side", (), dict(X={k: X for k, (_, X) in enumerate(s)})) for r, s in (("a", a), ("b", b))}
    g.w = type("W", (), dict(srv=type("V", (), dict(side=S))))
    g.p, g.contradiction = cg.Params(), check
    g.scans = {(r, k): q.astype(np.float32) for r, s in (("a", a), ("b", b)) for k, (q, _) in enumerate(s)}
    g.scans[("a", 0)] = None                         # the robot no longer has it
    g.scans[("b", 0)] = np.zeros((0, 3), np.float32)
    return g.judged("a", "b", range(len(a)), range(len(b)), T)


def test_a_right_one_that_the_error_limit_refuses():
    """Upper floors stand 1.3 m behind the lower one.  A looks no higher than the lower one, B sees both: B's upper points are paired
    with A's lower ones, the mean error is above the limit although the maps lie right on each other."""
    house = YARD[4:] + [(18, 30, -20, 20, 0, 3), (19.3, 30, -20, 20, 3, 14), (-30, -18, -20, 20, 0, 3), (-30, -19.3, -20, 20, 3, 14),
                        (-18, 18, 18, 30, 0, 3), (-18, 18, 19.3, 30, 3, 14), (-18, 18, -30, -18, 0, 3), (-18, 18, -30, -19.3, 3, 14)]
    a = side(MAP_A, [(0, -2 + i, 0.5, 0.6) for i in range(4)], house, high=4)
    b = side(MAP_B, [(90, 1.0, -6 + i, 0.9) for i in range(4)], house, high=55)
    was, now = dense(a, b, H, None), dense(a, b, H, cc.Contradiction())
    assert was["failed"] == ["gicp_fitness"] and "contradiction" not in was, was
    assert now["accepted"] and np.linalg.norm((inv(H) @ now["H"])[:3, 3]) < 0.1, now
    off = dense(a, b, pose(180, 0, 0, 0) @ H, cc.Contradiction())
    assert not off["accepted"], off


def test_a_wrong_one_that_the_error_limit_accepts():
    """Two stretches of one street that look alike but for a side street that A looks into.  B's wall stands in its mouth: those points
    have no partner within reach, so the error does not count them at all."""
    street = [(-60, 60, -5, -4, 0, 5), (-60, -32, 4, 5, 0, 5), (-24, 60, 4, 5, 0, 5), (-33, -32, 5, 40, 0, 5), (-24, -23, 5, 40, 0, 5)]
    street += [(x, x + 1, y, y + 1, 0, 2) for x in range(-55, 60, 10) for y in (-4, 3)]
    a = side(MAP_A, [(0, -38 + i, 0, 0.6) for i in range(4)], street)
    b = side(MAP_B, [(0, 12 + i, 0, 0.9) for i in range(4)], street)
    wrong = pose(0, -50, 0, 0) @ H                   # 50 m along the street
    was, now = dense(a, b, wrong, None), dense(a, b, wrong, cc.Contradiction())
    assert was["accepted"], was
    assert now["failed"] == ["contradiction"], now


def worker(**env):
    before = dict(os.environ)
    for k in [k for k in os.environ if k.startswith("SKID")]:
        del os.environ[k]
    os.environ.update(env)
    try:
        out = io.StringIO()
        return cw.Worker(CONFIG, ["robot1", "robot2"], out), json.loads(out.getvalue().splitlines()[0])
    finally:
        os.environ.clear()
        os.environ.update(before)


def test_the_switch():
    for env in ({}, dict(SKID_CROSS_CONTRADICTION="off"), dict(SKID_CROSS_CONTRADICTION="")):
        w, ready = worker(SKID_COMMERGEPP_GUIDED="on", **env)
        assert w.guided.contradiction is None and ready["event"] == "ready" and ready["contradiction"] is None, ready
    w, ready = worker(SKID_COMMERGEPP_GUIDED="on", SKID_CROSS_CONTRADICTION="on")
    assert ready["contradiction"]["max_share"] == 0.05 and ready["contradiction"]["min_compared"] == 500, ready
    for env in (dict(SKID_COMMERGEPP_GUIDED="on", SKID_CROSS_CONTRADICTION="yes"), dict(SKID_CROSS_CONTRADICTION="on")):
        try:
            worker(**env)
        except ValueError as e:
            assert "SKID_CROSS_CONTRADICTION" in str(e)
        else:
            raise AssertionError("accepted: %s" % env)
    code = "import test_contradiction as t, sys; del sys.modules['commergepp_contradiction']; t.worker(SKID_COMMERGEPP_GUIDED='on'); " \
           "assert 'commergepp_contradiction' not in sys.modules"
    subprocess.run([sys.executable, "-c", code], cwd=HERE, check=True)         # off: the module is not loaded


def test_in_the_worker():
    """The whole way of SKID_MATCHER=solid (test_solid.py) with the switch on and off."""
    import test_solid
    for value in ("off", "on"):
        os.environ["SKID_CROSS_CONTRADICTION"] = value
        try:
            E, _ = test_solid.run(45)
            G = [e for e in E if e["event"] == "guided_registration"]
            assert G and any(e["kept"] for e in G) and any(e["event"] == "join" for e in E)
            assert not any(e["event"] in ("guided_error", "error") for e in E)
            assert all(("contradiction" in e) == (value == "on") for e in G if e["kept"])
            test_solid.test_wrong_registration_is_not_kept()
        finally:
            del os.environ["SKID_CROSS_CONTRADICTION"]


if __name__ == "__main__":
    for name, f in list(globals().items()):
        if name.startswith("test_"):
            f()
            print("ok", name)
