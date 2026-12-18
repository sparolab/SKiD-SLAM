#!/usr/bin/env python3
"""SKID_MERGE_MIN_AREA: min_area_override (commergepp_worker.py) sets the worker's min_area from the env only, leaves
the config's default when unset, rejects values < 1; and a lower value lets the B10 shape (a 2 x 2 component among
scattered cells) count as a region where 6 did not. Plain asserts; numpy + scipy. Run: python3 <this file>"""
import os
import sys
from types import SimpleNamespace

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from commergepp_worker import min_area_override   # noqa: E402
from test_hold_tile_log import regions             # noqa: E402  (commergepp.selection.regions, copied)


def cfg():
    return SimpleNamespace(commergepp=SimpleNamespace(commerge=SimpleNamespace(min_area=6, threshold=0.30)))


def test_unset_keeps_the_default():
    assert min_area_override(cfg(), None).commergepp.commerge.min_area == 6
    assert min_area_override(cfg(), "").commergepp.commerge.min_area == 6


def test_value_overrides_only_min_area():
    c = min_area_override(cfg(), "3")
    assert c.commergepp.commerge.min_area == 3 and c.commergepp.commerge.threshold == 0.30


def test_rejects_below_one():
    for bad in ("0", "-2"):
        try:
            min_area_override(cfg(), bad)
        except ValueError:
            continue
        raise AssertionError(bad)


def test_lower_min_area_finds_the_standing_component():
    S = np.zeros((20, 20))
    S[::5, ::5] = 0.5                    # scattered single cells (16)
    S[7:9, 7:9] = 0.6                    # one 2 x 2 component (box 4), not touching them
    assert regions(S, 0.30, 6) == []
    found = regions(S, 0.30, min_area_override(cfg(), "4").commergepp.commerge.min_area)
    assert [(g.a0, g.a1, g.b0, g.b1) for g in found] == [(7, 9, 7, 9)]
    assert len(regions(S, 0.30, 1)) == 17  # every single cell (16) and the block: why the value needs the replay rule


if __name__ == "__main__":
    for name, f in sorted(globals().items()):
        if name.startswith("test_"):
            f()
            print("ok", name)
