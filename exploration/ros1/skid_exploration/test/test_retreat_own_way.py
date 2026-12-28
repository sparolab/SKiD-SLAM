import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', 'scripts'))
from retreat_own_way import OwnWay  # noqa: E402


def flown():
    w = OwnWay()
    for i in range(101):
        w.add((0.1 * i, 0.0, 2.0))      # from the arrival point (0, 0, 2) to x = 10
    return w


def test_spacing():
    assert all(math.dist(a, b) >= 0.5 - 1e-9 for a, b in zip(flown().points, list(flown().points)[1:]))


def test_nearest_to_the_target_first_and_only_nearer_than_now():
    c = flown().towards((0, 0, 2), (6.0, 0, 2))
    assert c[0] == (0.0, 0.0, 2.0)
    d = [math.dist(p, (0, 0, 2)) for p in c]
    assert d == sorted(d) and max(d) <= 5.5


def test_nothing_when_already_as_near_as_the_way_comes():
    assert flown().towards((0, 0, 2), (0.4, 0, 2)) == []
    assert OwnWay().towards((0, 0, 2), (5, 0, 2)) == []


def test_number_is_bounded():
    assert len(OwnWay(length=5).points) == 0
    w = OwnWay(length=5)
    for i in range(50):
        w.add((i, 0, 0))
    assert len(w.points) == 5 and len(flown().towards((0, 0, 2), (100, 0, 2))) <= 24
