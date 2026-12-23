#!/usr/bin/env python3
"""SKID_CROSS_LEVEL_GATE (commergepp_worker.py): the switch's values, the tilt of a frame transform, and the gate in the
worker's hypothesis hook -- a tilted hypothesis never reaches the server (no cross event, no pool), a level one does,
and with the switch off everything passes as before. Fixtures: two robot1 <- robot3 region registrations of run 11
(run 11, skid_merge/events_robot1.jsonl): 312.3 s kf 130->297 (tilted 2.72 deg, z 2.55 m) and 317.3 s kf 149->306
(level 0.14 deg, z 1.59 m). The Commerge++ package is replaced by a stub (only the hook is under test). Plain asserts,
numpy only. Run: python3 core/commergepp/test_cross_level_gate.py"""
import io
import json
import os
import sys
import types
from types import SimpleNamespace

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import commergepp_worker as W   # noqa: E402

TILTED = np.array([[0.962018, 0.272461, 0.016919, -26.86442], [-0.271509, 0.961412, -0.044377, 40.944186],
                   [-0.028358, 0.038098, 0.998872, 2.553435], [0, 0, 0, 1]])
LEVEL = np.array([[0.962922, 0.269773, 0.001842, -26.781728], [-0.269776, 0.962922, 0.001522, 40.84999],
                  [-0.001363, -0.001963, 0.999997, 1.593267], [0, 0, 0, 1]])


def stub_commergepp():
    """commergepp.selection / commergepp.inlier with just what Worker.__init__ and the hook touch."""
    pkg, sel, inl = (types.ModuleType(n) for n in ("commergepp", "commergepp.selection", "commergepp.inlier"))
    sel.mewc, sel.last_solve = (lambda M, t=0.0, s="": []), None

    class Server:
        def __init__(self, names, cfg):
            self.names, self.cfg, self.now, self.threshold, self.seen = names, cfg, 0.0, 0.3, []
            self.graph = SimpleNamespace(joined={names[0]})

        def _hypothesis(self, c):
            self.seen.append(c)

    def load(path):
        join = SimpleNamespace(min_clique=3, min_span=10, max_span=20)
        cc = SimpleNamespace(affinity="ratio", threshold=0.3, min_area=6, every=5, fit=0.08, fit_score="query",
                             solver="highs", max_edges=100, time_limit=10)
        return SimpleNamespace(key=0, residual_bits=4, incremental=False,
                               commergepp=SimpleNamespace(join=join, commerge=cc))
    inl.Server, inl.load = Server, load
    pkg.selection, pkg.inlier = sel, inl
    sys.modules.update({"commergepp": pkg, "commergepp.selection": sel, "commergepp.inlier": inl})


class Cross:
    """A hypothesis whose frame transform is H (X_a = H, T = X_b = I)."""

    def __init__(self, H, a, b):
        self.H, self.T, self.X_a, self.X_b = H, np.eye(4), H, np.eye(4)
        self.ra, self.rb, self.a, self.b, self.score, self.accepted = "a", "c", a, b, 0.4, False


def worker(value):
    names = ("commergepp", "commergepp.selection", "commergepp.inlier")
    saved = {n: sys.modules[n] for n in names if n in sys.modules}
    before = os.environ.get("SKID_CROSS_LEVEL_GATE")
    try:
        return _worker(value)
    finally:                                     # the stub and the switch are not left for other tests of the session
        os.environ.pop("SKID_CROSS_LEVEL_GATE", None)
        if before is not None:
            os.environ["SKID_CROSS_LEVEL_GATE"] = before
        for n in names:
            sys.modules.pop(n, None)
        sys.modules.update(saved)


def _worker(value):
    stub_commergepp()
    os.environ.pop("SKID_CROSS_LEVEL_GATE", None)
    if value is not None:
        os.environ["SKID_CROSS_LEVEL_GATE"] = value
    for k in ("SKID_COMMERGEPP_RSSI", "SKID_COMMERGEPP_GUIDED", "SKID_MEET_DIRECT", "SKIDPP_COMMERGEPP_CROSSES",
              "SKID_MERGE_MIN_AREA"):
        os.environ.pop(k, None)
    out = io.StringIO()
    return W.Worker("unused.yaml", ["robot1", "robot2", "robot3"], out), out


def events(out):
    return [json.loads(l) for l in out.getvalue().splitlines() if l]


def test_switch_values():
    assert W.level_gate(None) is None and W.level_gate("") is None and W.level_gate("off") is None
    assert W.level_gate("on") == W.LEVEL_MAX_DEG == 1.0
    for bad in ("true", "1", "ON", "level"):
        try:
            W.level_gate(bad)
        except ValueError:
            continue
        raise AssertionError(bad)


def test_tilt_of_the_run11_registrations():
    assert abs(W.tilt_deg(TILTED) - 2.72) < 0.01, W.tilt_deg(TILTED)
    assert abs(W.tilt_deg(LEVEL) - 0.14) < 0.01, W.tilt_deg(LEVEL)
    assert W.tilt_deg(np.eye(4)) == 0.0
    yaw = np.eye(4)
    yaw[:2, :2] = [[0.0, -1.0], [1.0, 0.0]]        # a pure yaw turn is level
    assert W.tilt_deg(yaw) < 1e-9


def test_gate_on_drops_the_tilted_one_only():
    w, out = worker("on")
    tilted, level = Cross(TILTED, 297, 130), Cross(LEVEL, 306, 149)
    w.srv._hypothesis(tilted)
    w.srv._hypothesis(level)
    assert w.srv.seen == [level]                                    # only the level one reaches the server
    assert w.level_rejected == 1 and tilted.level_rejected and not getattr(level, "level_rejected", False)
    ev = [e for e in events(out) if e["event"] == "level_rejected"]
    assert len(ev) == 1 and ev[0]["target_keyframe_id"] == 297 and ev[0]["source_keyframe_id"] == 130
    assert ev[0]["hypothesis"] is False and abs(ev[0]["tilt_deg"] - 2.72) < 0.01 and ev[0]["max_deg"] == 1.0
    assert w.hypothesis(tilted)["level_rejected"] and "level_rejected" not in w.hypothesis(level)


def test_gate_off_and_unset_pass_everything():
    for value in ("off", None):
        w, out = worker(value)
        tilted, level = Cross(TILTED, 297, 130), Cross(LEVEL, 306, 149)
        w.srv._hypothesis(tilted)
        w.srv._hypothesis(level)
        assert w.srv.seen == [tilted, level] and w.level_rejected == 0
        assert not any(e["event"] == "level_rejected" for e in events(out))
        assert abs(w.hypothesis(tilted)["tilt_deg"] - 2.72) < 0.01 and abs(w.hypothesis(level)["tilt_deg"] - 0.14) < 0.01


def test_bad_value_stops_the_worker():
    try:
        worker("yes")
    except ValueError:
        return
    raise AssertionError("SKID_CROSS_LEVEL_GATE=yes accepted")


if __name__ == "__main__":
    for name, f in sorted(globals().items()):
        if name.startswith("test_"):
            f()
            print("ok", name)
