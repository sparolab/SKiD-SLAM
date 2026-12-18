"""SKID_DRONE_GROUND_CAP (gbplanner_aerial_bridge.py ground_cap): the goal heights the bridge sends with and without
the cap. The bridge's flyable() is the real one; the backend's query_state stands in as a map: ground measured at
z 0 for x < 10 m, unmeasured beyond; free space everywhere; the backend's band rules (known ground: 0.8 .. 5.0 m
above it; unknown ground: within 5 m of the body). Needs rospy and the workspace's messages; no ROS master.

    python3 -m pytest -p no:cacheprovider -s test_gbplanner_aerial_bridge_ground_cap.py   (in this folder)
"""
import math
import os
import sys
import types

import pytest

sys.dont_write_bytecode = True
rospy = pytest.importorskip('rospy')
pytest.importorskip('skid_aerial_navigation.msg')
HERE = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'scripts'))
import gbplanner_aerial_bridge as bridge  # noqa: E402

BODY_Z = 2.4


def query(header=None, snapshot_id=0, positions=()):
    state, known, height = [], [], []
    for p in positions:
        k = p.x < 10.0
        if k:
            s = bridge.FREE if 0.8 <= p.z <= 5.0 else bridge.AGL_INVALID
        else:
            s = bridge.FREE if abs(p.z - BODY_Z) <= 5.0 else bridge.AGL_INVALID
        state.append(s); known.append(k); height.append(0.0 if k else float('nan'))
    return types.SimpleNamespace(snapshot_valid=True, snapshot_id=7, state=state, ground_known=known,
                                 ground_height=height)


class Service:
    def wait_for_service(self, timeout=None):
        return True

    def __call__(self, **kwargs):
        return query(**kwargs)


def make(cap, last_ground=(0.0, 0.0, 0.0), height_floor=False):
    b = bridge.AerialBridge.__new__(bridge.AerialBridge)
    b.frame, b.state_srv, b.event = 'robot3/map', Service(), lambda *a, **k: None
    b.min_agl, b.max_agl, b.agl_margin = 0.8, 5.0, 0.3
    b.height_floor, b.unknown_ground_range, b.unknown_ground_margin = height_floor, 6.0, 0.3
    b.last_ground = last_ground
    b.ground_cap = cap
    b.measurable_agl = bridge.measurable_agl(0.20, 3.0, 0.6, 37.8)
    b.cap_agl = min(b.max_agl, b.measurable_agl) if cap else b.max_agl
    return b


@pytest.fixture(autouse=True)
def no_clock(monkeypatch):
    monkeypatch.setattr(bridge.rospy.Time, 'now', staticmethod(lambda: rospy.Time(100)))


TOP = 0.20 + 2.7 / math.tan(math.radians(37.8)) - 0.3      # 3.38 m: measurable AGL less the margin


def test_the_measurable_height_follows_from_the_blind_cone_and_the_fit_radius():
    assert bridge.measurable_agl(0.20, 3.0, 0.6, 37.8) == pytest.approx(3.68, abs=0.01)
    # no ring left at all: the hovering body has no ground samples within the fit radius
    assert bridge.measurable_agl(0.20, 3.3, 0.6, 37.8) == pytest.approx(0.20 + 3.0 / math.tan(math.radians(37.8)))


def test_without_the_cap_goals_are_as_before():
    b = make(cap=False)
    assert b.flyable([(5.0, 0.0, 4.5)]) == (((5.0, 0.0, 4.5), 0, False), 'free')       # known ground, 4.5 m AGL
    assert b.flyable([(20.0, 0.0, 7.0)]) == (((20.0, 0.0, 7.0), 0, False), 'free')     # unknown ground: no cap
    (goal, _, moved), why = b.flyable([(5.0, 0.0, 6.0)])                                 # above the band: to 4.7
    assert moved and goal[2] == pytest.approx(4.7) and why == 'free_after_height_move'


def test_over_measured_ground_the_band_top_is_the_measurable_height():
    b = make(cap=True)
    (goal, _, moved), why = b.flyable([(5.0, 0.0, 4.5)])
    assert moved and goal[2] == pytest.approx(TOP) and why == 'free_below_height_cap'
    (goal, _, moved), why = b.flyable([(5.0, 0.0, 6.0)])
    assert moved and goal[2] == pytest.approx(TOP)
    assert b.flyable([(5.0, 0.0, 2.0)]) == (((5.0, 0.0, 2.0), 0, False), 'free')       # inside: unchanged


def test_over_unmeasured_ground_the_last_measured_ground_stands_in():
    b = make(cap=True, last_ground=(0.0, 0.0, -1.0))
    (goal, _, moved), why = b.flyable([(20.0, 0.0, 7.0)])
    assert moved and goal[2] == pytest.approx(-1.0 + TOP) and why == 'free_below_height_cap'
    assert b.flyable([(20.0, 0.0, 1.0)]) == (((20.0, 0.0, 1.0), 0, False), 'free')
    # more than 5 m above the body over unknown ground (the backend refuses it): brought down as well
    (goal, _, moved), why = b.flyable([(20.0, 0.0, 9.0)])
    assert moved and goal[2] == pytest.approx(-1.0 + TOP)


def test_the_climb_over_unknown_ground_stops_at_the_cap():
    """Run 8 (4eTueu): each goal up to 5 m above the body over unknown ground; with the cap the height stays."""
    for cap, expect_top in ((False, None), (True, TOP)):
        global BODY_Z
        b, z = make(cap=cap), 2.4
        for _ in range(6):
            BODY_Z = z
            (goal, _, _), _ = b.flyable([(20.0, 0.0, z + 2.0)])                         # the planner asks 2 m higher
            z = goal[2]
        if expect_top is None:
            assert z == pytest.approx(2.4 + 12.0)
        else:
            assert z == pytest.approx(expect_top)
    BODY_Z = 2.4


def test_without_any_measured_ground_nothing_is_capped():
    b = make(cap=True, last_ground=None)
    assert b.flyable([(20.0, 0.0, 7.0)]) == (((20.0, 0.0, 7.0), 0, False), 'free')


def test_a_capped_goal_that_is_not_free_below_is_not_flown_at_its_height():
    b = make(cap=True)
    real = b.state_srv

    class Blocked(Service):
        def __call__(self, **kwargs):
            a = real(**kwargs)
            if kwargs.get('snapshot_id'):                                                # the second query
                a.state = [bridge.OCCUPIED if hasattr(bridge, 'OCCUPIED') else 2 for _ in a.state]
            return a
    b.state_srv = Blocked()
    (goal, i, moved), why = b.flyable([(20.0, 0.0, 7.0), (20.0, 0.0, 2.0)])
    assert i == 1 and goal == (20.0, 0.0, 2.0) and why == 'free'
