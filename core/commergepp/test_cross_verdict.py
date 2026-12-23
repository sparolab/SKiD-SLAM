#!/usr/bin/env python3
"""The order robot_merge.cpp relies on: a cross between two joined robots (stage after_join) is followed at once by its
cross_verdict (gate graph_chi2); a cross before the join gets its verdict only when its pair's pool is emptied.
Commerge++ is replaced by the stub of test_cross_level_gate.py. Run: python3 core/commergepp/test_cross_verdict.py"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from test_cross_level_gate import LEVEL, Cross, events, worker   # noqa: E402


def crosses(joined, accepted):
    w, out = worker(None)
    w.crosses, w.srv.pairs = True, {}
    w.srv.graph.joined = set(joined)
    super_hook = type(w.srv).__mro__[1]._hypothesis
    pool = []

    def server(self, c):                    # the server's own hook: a joined pair is gated at once, else it waits
        super_hook(self, c)
        if {c.ra, c.rb} <= self.graph.joined:
            c.accepted = accepted[len(self.seen) - 1]
        else:
            pool.append(c)
            self.pairs[(c.ra, c.rb)] = type("Pair", (), {"pool": pool})
    type(w.srv).__mro__[1]._hypothesis = server
    for k in range(len(accepted)):
        w.srv._hypothesis(Cross(LEVEL, k, k))
    return [e for e in events(out) if e["event"] in ("cross", "cross_verdict")]


def test_after_join_verdict_follows_its_cross():
    ev = crosses("ac", [True, False, True])
    assert [e["event"] for e in ev] == ["cross", "cross_verdict"] * 3
    for c, v in zip(ev[::2], ev[1::2]):
        assert c["stage"] == "after_join" and v["cross_id"] == c["cross_id"] and v["gate"] == "graph_chi2"
    assert [v["accepted"] for v in ev[1::2]] == [True, False, True]


def test_before_join_has_no_verdict_yet():
    ev = crosses("a", [False, False])
    assert [(e["event"], e["stage"]) for e in ev] == [("cross", "before_join")] * 2


if __name__ == "__main__":
    for name, f in sorted(globals().items()):
        if name.startswith("test_"):
            f()
            print("ok", name)
