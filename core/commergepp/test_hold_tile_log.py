#!/usr/bin/env python3
"""SKID_HOLD_TILE_LOG: hold_tile_record (commergepp_worker.py) on the B10 shape, scattered cells >= threshold that make
no region (2FQ3AA: 164 such cells, no region), and on a diagonal band that makes one. Plain asserts; needs numpy only
(scipy for the reference labelling). Run: python3 core/commergepp/test_hold_tile_log.py"""
import os
import sys
from dataclasses import dataclass

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from commergepp_worker import hold_tile_record   # noqa: E402


@dataclass
class Region:          # the fields of commergepp.selection.Region the record reads
    a0: int
    a1: int
    b0: int
    b1: int
    mean: float

    @property
    def area(self):
        return (self.a1 - self.a0) * (self.b1 - self.b0)


def regions(S, threshold, min_area):   # commergepp.selection.regions (selection.py:100-113)
    from scipy.ndimage import find_objects, label
    lab, _ = label(S >= threshold, structure=np.ones((3, 3), dtype=bool))
    out = [Region(sl[0].start, sl[0].stop, sl[1].start, sl[1].stop, float(S[sl].mean())) for sl in find_objects(lab)]
    return sorted([r for r in out if r.area >= min_area], key=lambda r: -r.mean)


def test_scattered_cells_logged_without_a_region():
    S = np.zeros((30, 30))
    S[::3, ::3] = 0.5                      # 100 isolated cells >= 0.30: no 8-connected component of box area >= 6
    found = regions(S, 0.30, 6)
    rec = hold_tile_record(S, found, 0.30, (False, False), (True, True), False, "")
    assert rec["over"] == 100 and rec["max"] == 0.5 and rec["regions"] == []
    assert rec["left"] == [False, False] and rec["still"] == [True, True] and rec["skip"] == ""


def test_band_region_logged_with_rows_and_columns():
    S = np.zeros((30, 30))
    for i in range(5):
        S[10 + i, 4 + i] = 0.6                 # a diagonal band: one component, box 5 x 5
    found = [Region(g.a0 + 100, g.a1 + 100, g.b0 + 40, g.b1 + 40, g.mean) for g in regions(S, 0.30, 6)]
    rec = hold_tile_record(S, found, 0.30, (False, True), (False, True), True, "moving")
    assert rec["over"] == 5
    assert rec["regions"] == [dict(a=[110, 115], b=[44, 49], mean=0.12, area=25)], rec["regions"]
    assert rec["held"] is True and rec["skip"] == "moving"


def test_empty_tile():
    rec = hold_tile_record(np.zeros((0, 3)), [], 0.30, (False, False), (True, False), False, "")
    assert rec["max"] == 0.0 and rec["over"] == 0 and rec["regions"] == []


if __name__ == "__main__":
    for name, f in sorted(globals().items()):
        if name.startswith("test_"):
            f()
            print("ok", name)
