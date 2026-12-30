#!/usr/bin/env python3
"""SKID_MEET_DIRECT (commergepp_meet.py) on a synthetic meeting: the trigger (both standing near the anchor, levels
recent), the anchor cut (last 20 m of path, every 5 m, standing keyframes one place), and the re-arm after a robot
moved 2 m. Plain asserts, numpy only. Run: python3 core/commergepp/test_meet_direct.py"""
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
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


def test_retry_without_motion_is_off_by_default_and_bounded_when_on():
    pr, ps = np.zeros(3), np.array([1.0, 0, 0])
    lv = lambda now: ((now, -35.0), (now, -35.0))
    t = M.Trigger(M.Params())                                   # default: no retry in place, ever
    assert t.check("ab", 100.0, (True, True), lv(100.0), pr, ps)
    assert not any(t.check("ab", 100.0 + k, (True, True), lv(100.0 + k), pr, ps) for k in range(1, 600))
    p = M.Params()
    p.retry_s, p.retry_max = 30.0, 2
    t = M.Trigger(p)
    assert t.check("ab", 100.0, (True, True), lv(100.0), pr, ps)
    assert not t.check("ab", 129.0, (True, True), lv(129.0), pr, ps)
    assert t.why_not("ab", 129.0, (True, True), lv(129.0), pr, ps) == "not_moved"
    assert not t.check("ab", 131.0, (True, False), lv(131.0), pr, ps)              # the other conditions still hold
    assert t.why_not("ab", 131.0, (True, False), lv(131.0), pr, ps) == "not_standing"
    assert t.n.get("ab", 0) == 0                                                   # a blocked retry is not used up
    assert t.check("ab", 131.0, (True, True), lv(131.0), pr, ps)                   # retry 1
    assert t.check("ab", 162.0, (True, True), lv(162.0), pr, ps)                   # retry 2
    assert not t.check("ab", 500.0, (True, True), lv(500.0), pr, ps)               # retry_max
    assert t.why_not("ab", 500.0, (True, True), lv(500.0), pr, ps) == "retries_used"
    assert t.check("ab", 501.0, (True, True), lv(501.0), pr + np.array([2.5, 0, 0]), ps)   # moved: a new episode
    assert t.n["ab"] == 0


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


def test_fires_only_with_exactly_one_robot_joined():
    """A pair with neither robot in this worker's map (robot1-robot2 seen by robot3 before it joined) or with
    both in gets no episode; one in, one out does."""
    from types import SimpleNamespace as NS
    ka, PA = track()
    kb, PB = track(drive_m=30.0)
    kb = [k + 1000 for k in kb]
    T = lambda q: np.r_[np.c_[np.eye(3), q], [[0, 0, 0, 1]]]
    mk = lambda ks, P: NS(keys=ks, X={k: T(q) for k, q in zip(ks, P)})
    for joined, want in ((set(), 0), ({"a", "b"}, 0), ({"b"}, 5)):
        calls = []

        class Srv:
            threshold = 0.08
            side = {"a": mk(ka, PA), "b": mk(kb, PB)}
            pairs = {("a", "b"): NS()}
            graph = NS(joined=joined)

            def _register(self, pair, SA, SB, a0, b0):
                calls.append(1)
                return NS(a=a0, b=b0, score=0.01), (len(SA), len(SB))

        w = NS(srv=Srv(), id={"a": "robot1", "b": "robot2"}, guided=NS(next_id=1, checks={}),
               say=lambda e, **f: None, standing_any=lambda side_: True)
        m = M.Meet(w, M.Params())
        m.note_level("a", 99.0, -35.0)
        m.note_level("b", 99.0, -36.0)
        m.step(100.0)
        assert len(calls) == want, (joined, len(calls))


def _episode_registrations(pair, joined):
    """Registrations a meeting of ``pair`` (both standing, recent levels above the trigger) gets in a worker whose
    map holds ``joined``; robots a (the worker's own, Commerge++'s reference), b, c."""
    from types import SimpleNamespace as NS
    T = lambda q: np.r_[np.c_[np.eye(3), q], [[0, 0, 0, 1]]]
    side = {}
    for i, r in enumerate("abc"):
        ks, P = track(drive_m=30.0)
        side[r] = NS(keys=[k + 1000 * i for k in ks], X={k + 1000 * i: T(q) for k, q in zip(ks, P)})
    calls = []

    class Srv:
        threshold = 0.08
        pairs = {pair: NS()}
        graph = NS(joined=set(joined))

        def _register(self, pair, SA, SB, a0, b0):
            calls.append(1)
            return NS(a=a0, b=b0, score=0.01), (len(SA), len(SB))

    Srv.side = side
    w = NS(srv=Srv(), id={"a": "robot3", "b": "robot1", "c": "robot2"}, guided=NS(next_id=1, checks={}),
           say=lambda e, **f: None, standing_any=lambda side_: True)
    m = M.Meet(w, M.Params())
    for r in pair:
        m.note_level(r, 99.0, -35.0)
    m.step(100.0)
    return len(calls)


def test_first_meeting_own_worker_fires_third_worker_does_not():
    """First meeting, nobody joined yet: the worker's own robot is its map's reference, so in robot3's worker the
    pair (robot3, robot1) has exactly one robot in and gets an episode; robot1-robot2 there has none in and gets
    none (they are handled in robot1's and robot2's own workers)."""
    assert _episode_registrations(("a", "b"), {"a"}) > 0
    assert _episode_registrations(("b", "c"), {"a"}) == 0


def test_real_worker_starts_with_its_own_robot_joined():
    """The premise of the test above, on the real worker when Commerge++ is importable: the C++ side lists the
    worker's own robot first (robot_merge.cpp, order{id_}) and Commerge++ makes the first robot the reference,
    joined from the start (merger.py MultiGraph(reference=names[0]), graph.py joined = {reference})."""
    try:
        import io
        import commergepp_worker as W
        w = W.Worker(os.path.join(HERE, "commergepp_inlier.yaml"), ["robot3", "robot1", "robot2"], io.StringIO())
    except ImportError as error:
        print("skip test_real_worker_starts_with_its_own_robot_joined:", error)
        return
    assert w.srv.graph.joined == {"a"} and w.id["a"] == "robot3"


def test_trigger_reads_the_arrival_level_not_the_measured_one():
    """The meeting trigger's level is record A (the level each robot's own arrival rule reads, a drone's at the
    reference antenna height), never record R (the measured level, which the RSSI gate keeps using). The two differ:
    a drone at P measured -41.4 dBm while its arrival rule read more than -40."""
    import struct
    from types import SimpleNamespace as NS
    import commergepp_worker as W
    seen = []
    w = NS(meet=M.Meet(NS(), M.Params()), rssi=NS(sample=lambda *a: seen.append(a)), names="abc")
    W.Worker.level(w, 2, "anchor_1", 99.0, -41.4, -28.1)
    assert seen and "c" not in w.meet.level             # measured: to the RSSI gate only
    robot, stamp, dbm = struct.unpack_from("<Bdd", struct.pack("<Bdd", 2, 99.0, -38.6))   # record A's body
    W.Worker.arrival(w, robot, stamp, dbm)
    assert w.meet.level["c"] == (99.0, -38.6)
    assert w.meet.trigger.check(("a", "c"), 100.0, (True, True), ((99.5, -37.0), w.meet.level["c"]), np.zeros(3),
                                np.zeros(3))
    W.Worker.arrival(NS(meet=None, names="abc"), 0, 1.0, -30.0)    # switch off: nothing to note


def _proximity_world(joined, fits=(0.5, 0.01), names="ab"):
    """A fake server / guided module for Meet.proximity: robots a (the worker's own) and b, the map holds ``joined``."""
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
        pairs = {("a", "b"): NS(pool=[])}
        graph = NS(joined=set(joined))

        def _register(self, pair, SA, SB, a0, b0):
            calls.append((list(SA), list(SB), a0, b0))
            return NS(a=a0, b=b0, score=fits[(len(calls) - 1) % len(fits)], accepted=False), (len(SA), len(SB))

        def _hypothesis(self, c):
            raise AssertionError("not before the dense check")

    class G:
        next_id, checks = 1, {}

        def distinct(self, r, ks):
            return ks[:10]

        def ask(self, check, stage, now):
            asked.append((stage, check))

    w = NS(srv=Srv(), names=names, id={"a": "robot1", "b": "robot2"}, guided=G(),
           say=lambda e, **f: said.append((e, f)), standing_any=lambda side_: False)
    return w, calls, asked, said


def test_proximity_episode_lifts_only_the_trigger():
    """SKID_MEET_MATE_REGISTER: Meet.proximity runs the same episode for the named teammate with both robots in the
    map, nobody standing and no anchor level; the candidates go to the same dense check, tagged; the closing event
    comes when the dense check is done and counts what passed."""
    for joined in ({"a", "b"}, {"a"}):
        w, calls, asked, said = _proximity_world(joined)
        m = M.Meet(w, M.Params(), direct=False)
        m.step(100.0)                                   # the module's own trigger is off
        assert not calls
        m.proximity("b", 100.0, n=7)
        assert len(calls) == 5 and len(asked) == 1 and asked[0][0] == "candidates"
        check = asked[0][1]
        assert check["source"] == "meet_proximity" and check["proximity"] is True and len(check["anchors"]) == 3
        assert all(f.get("trigger") == "proximity" and f.get("meeting") == 7 for e, f in said if e == "meet_direct")
        assert not [1 for e, f in said if e == "meet_proximity"]            # not before the dense check
        kept = [c for c, *_ in check["anchors"]][:2]                         # the dense check kept two
        if len(joined) == 2:
            kept[0].accepted = True                                          # the graph check took one of them
        else:
            w.srv.pairs[("a", "b")].pool.extend(kept)
        check["on_done"](kept, 103.0)
        done = [f for e, f in said if e == "meet_proximity"]
        assert len(done) == 1 and done[0]["result"] == "done" and done[0]["meeting"] == 7
        assert (done[0]["registrations"], done[0]["passed_fit"], done[0]["passed_dense"]) == (5, 3, 2)
        if len(joined) == 2:
            assert done[0]["path"] == "graph_check" and done[0]["added"] == 1 and not done[0]["joined"]
        else:
            assert done[0]["path"] == "pool" and done[0]["added"] == 2 and done[0]["pool"] == [0, 2]


def test_proximity_episode_without_a_fit_closes_at_once():
    w, calls, asked, said = _proximity_world({"a", "b"}, fits=(0.01,))
    m = M.Meet(w, M.Params(), direct=False)
    m.proximity("b", 100.0, n=1)
    assert len(calls) == 5 and not asked
    done = [f for e, f in said if e == "meet_proximity"]
    assert len(done) == 1 and done[0]["passed_fit"] == 0 and done[0]["added"] == 0 and done[0]["result"] == "done"


def test_proximity_gate_rejected_hypotheses_are_not_counted_as_added():
    w, calls, asked, said = _proximity_world({"a"})
    m = M.Meet(w, M.Params(), direct=False)
    m.proximity("b", 100.0, n=2)
    kept = [c for c, *_ in asked[0][1]["anchors"]][:2]
    kept[0].level_rejected = True                       # SKID_CROSS_LEVEL_GATE dropped it in Server._hypothesis
    asked[0][1]["on_done"](kept, 101.0)
    done = [f for e, f in said if e == "meet_proximity"][0]
    assert done["passed_dense"] == 2 and done["gate_rejected"] == 1 and done["added"] == 1


def test_proximity_not_attempted_cases():
    w, calls, asked, said = _proximity_world({"a"})
    m = M.Meet(w, M.Params(), direct=False)
    w.srv.pairs = {}
    m.proximity("b", 100.0, n=3)
    assert not calls and said[-1][0] == "meet_proximity" and said[-1][1]["reason"] == "no_pair"
    w, calls, asked, said = _proximity_world({"a"})
    w.guided = None
    M.Meet(w, M.Params(), direct=False).proximity("b", 100.0, n=4)
    assert not calls and said[-1][1]["reason"] == "needs_guided"


def test_the_meetings_own_trigger_is_unchanged_by_the_new_argument():
    """Meet(...) with its default direct=True: with both robots in the map step() starts no episode."""
    w, calls, asked, said = _proximity_world({"a", "b"})
    w.standing_any = lambda side_: True
    m = M.Meet(w, M.Params())
    m.note_level("a", 99.0, -35.0)
    m.note_level("b", 99.0, -36.0)
    m.step(100.0)
    assert not calls


if __name__ == "__main__":
    for name, f in sorted(globals().items()):
        if name.startswith("test_"):
            f()
            print("ok", name)
