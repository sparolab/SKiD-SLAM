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
    b.ground_cap_stale, b.ground_cap_stale_age, b.ground_cap_stale_range = False, 5.0, 5.0
    b.last_ground_at, b.stale_logged, b.start_blocked_logged = None, None, None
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


# ---------------------------------------------------------------------------------------------------------------
# SKID_DRONE_GROUND_CAP_STALE and the start-blocked log line: a recorded run, robot3 (its own map frame).
#   423.6 s  last measured ground: body (70.362, -7.455, 0.414), AGL 3.2 -> ground -2.786
#   424-491.6 s  ground unknown (no plane in the fit); the body flies at the cap, -2.786 + 3.38 = 0.59
#   488.4 s  goal seq 62: body (61.755, -15.067, 0.586); the planner's path end (60.879, -20.828, 1.886); ground
#            unknown under both; the cap sent the goal at z 0.584
#   501.6 s  arrival there, on a raised terrace, ground measured again: AGL 0.49 < min_agl 0.8, every start refused
RUN_LAST_GROUND = (70.362, -7.455, -2.786)
RUN_LAST_GROUND_S = 423.6
RUN_BODY_Z = 0.586
RUN_GOAL = (60.879, -20.828, 1.886)
RUN_NOW_S = 488.4


class RunMap(Service):
    """The backend's answers at 488.4 s: ground unknown everywhere near, free space within 5 m of the body height."""

    def __init__(self):
        self.queries = 0

    def __call__(self, header=None, snapshot_id=0, positions=()):
        self.queries += 1
        state = [bridge.FREE if abs(p.z - RUN_BODY_Z) <= 5.0 else bridge.AGL_INVALID for p in positions]
        return types.SimpleNamespace(snapshot_valid=True, snapshot_id=7, state=state,
                                     ground_known=[False] * len(state), ground_height=[float('nan')] * len(state))


def make_run(stale, height_floor=False):
    b = make(cap=True, last_ground=RUN_LAST_GROUND, height_floor=height_floor)
    b.ground_cap_stale = stale
    b.last_ground_at = rospy.Time.from_sec(RUN_LAST_GROUND_S)
    b.state_srv = RunMap()
    b.events = []
    b.event = lambda name, **fields: b.events.append((name, fields))
    return b


def at(monkeypatch, seconds):
    monkeypatch.setattr(bridge.rospy.Time, 'now', staticmethod(lambda: rospy.Time.from_sec(seconds)))


def test_the_stale_rule():
    assert bridge.last_ground_stale(None, 0.0, 5.0, 5.0)                    # no time known
    assert not bridge.last_ground_stale(5.0, 5.0, 5.0, 5.0)
    assert bridge.last_ground_stale(5.1, 0.0, 5.0, 5.0)                     # too old
    assert bridge.last_ground_stale(0.5, 5.1, 5.0, 5.0)                     # too far from the goal
    age = RUN_NOW_S - RUN_LAST_GROUND_S
    distance = math.hypot(RUN_GOAL[0] - RUN_LAST_GROUND[0], RUN_GOAL[1] - RUN_LAST_GROUND[1])
    assert age == pytest.approx(64.8) and distance == pytest.approx(16.4, abs=0.1)
    assert bridge.last_ground_stale(age, distance, 5.0, 5.0)


def test_run_hvnwsl_as_flown_the_cap_on_the_old_ground_holds_the_goal_at_the_body_height(monkeypatch):
    """Switch off: the planner wanted 1.886, the cap over the 65 s old lower ground gives 0.59 (logged 0.584)."""
    at(monkeypatch, RUN_NOW_S)
    b = make_run(stale=False)
    (goal, _, moved), why = b.flyable([RUN_GOAL])
    assert moved and why == 'free_below_height_cap'
    assert goal[2] == pytest.approx(RUN_LAST_GROUND[2] + TOP) == pytest.approx(0.584, abs=0.03)
    assert abs(goal[2] - RUN_BODY_Z) < 0.03                                 # level with the body: 0.49 m AGL on arrival
    assert not b.events


def test_run_hvnwsl_with_the_switch_the_stale_cap_is_not_applied_and_the_goal_keeps_the_planners_height(monkeypatch):
    at(monkeypatch, RUN_NOW_S)
    b = make_run(stale=True)
    assert b.flyable([RUN_GOAL]) == ((RUN_GOAL, 0, False), 'free')          # z 1.886, not 0.584
    # over the ground measured on arrival (0.093 in the run) that is 1.79 m AGL: inside the band [0.8, 5.0]
    assert 0.8 <= RUN_GOAL[2] - 0.093 <= 5.0
    assert b.state_srv.queries == 1                                          # nothing moved, no second query
    name, fields = b.events[0]
    assert name == 'ground_cap_stale' and len(b.events) == 1
    assert fields['cap_top'] == pytest.approx(0.599, abs=0.01) and fields['last_ground'] == pytest.approx(-2.786)
    assert fields['last_ground_age_s'] == pytest.approx(64.8)
    assert fields['last_ground_distance_m'] == pytest.approx(16.4, abs=0.1)
    # a goal the backend refuses (more than 5 m above the body over unknown ground) is not flown, as without the cap
    assert b.flyable([(60.879, -20.828, 7.0)])[0] is None
    # goal_height_floor acts as without the cap (the old ground is farther than its 6 m range: nothing raised)
    b = make_run(stale=True, height_floor=True)
    assert b.flyable([RUN_GOAL]) == ((RUN_GOAL, 0, False), 'free')


def test_with_a_fresh_ground_near_the_goal_the_cap_is_as_before(monkeypatch):
    near = (RUN_LAST_GROUND[0] - 3.0, RUN_LAST_GROUND[1], 1.886)             # 3 m from the last ground
    at(monkeypatch, RUN_LAST_GROUND_S + 2.0)                                 # 2 s old
    for stale in (False, True):
        b = make_run(stale=stale)
        (goal, _, moved), why = b.flyable([near])
        assert moved and why == 'free_below_height_cap' and goal[2] == pytest.approx(RUN_LAST_GROUND[2] + TOP)
        assert not b.events
    # either limit alone makes it stale: 6 s old, or 6 m away
    at(monkeypatch, RUN_LAST_GROUND_S + 6.0)
    assert make_run(stale=True).flyable([near]) == ((near, 0, False), 'free')
    at(monkeypatch, RUN_LAST_GROUND_S + 2.0)
    far = (RUN_LAST_GROUND[0] - 6.0, RUN_LAST_GROUND[1], 1.886)
    assert make_run(stale=True).flyable([far]) == ((far, 0, False), 'free')


def test_over_measured_ground_the_switch_changes_nothing(monkeypatch):
    at(monkeypatch, 100.0)
    b = make(cap=True)                                                       # ground measured for x < 10
    b.ground_cap_stale, b.last_ground_at = True, rospy.Time.from_sec(10.0)   # 90 s old
    (goal, _, moved), why = b.flyable([(5.0, 0.0, 4.5)])
    assert moved and goal[2] == pytest.approx(TOP) and why == 'free_below_height_cap'


def test_the_cost_of_the_switch_the_climb_over_unknown_ground_is_no_longer_stopped_once_the_ground_is_stale(monkeypatch):
    """Run 8 (4eTueu) again: with a stale ground each goal may again be up to 5 m above the body, as without the cap."""
    global BODY_Z
    at(monkeypatch, 100.0)
    b, z = make(cap=True), 2.4
    b.ground_cap_stale, b.last_ground_at = True, rospy.Time.from_sec(10.0)
    for _ in range(6):
        BODY_Z = z
        (goal, _, _), _ = b.flyable([(20.0, 0.0, z + 2.0)])
        z = goal[2]
    BODY_Z = 2.4
    assert z == pytest.approx(2.4 + 12.0)


def status_message(body_state, stamp_s, agl=0.491):
    return types.SimpleNamespace(header=types.SimpleNamespace(stamp=rospy.Time.from_sec(stamp_s)), map_ready=True,
                                 body_state=body_state, state='HOLD', reason='start_not_observed_body_free_or_agl',
                                 ground_known=True, agl=agl,
                                 body_position=types.SimpleNamespace(x=60.879, y=-20.828, z=0.584))


def test_run_hvnwsl_the_blocked_planner_start_is_logged_once_per_ten_seconds():
    """530.8 s: stalled -> planner_restart -> started False; ready_to_fly needs body_state FREE, the body is
    AGL_INVALID: nothing was logged from then on. Now one line per 10 s; none when the body is FREE."""
    b = make(cap=True)
    b.events = []
    b.event = lambda name, **fields: b.events.append((name, fields))
    b.airborne = True
    for t in (531.0, 531.2, 536.0, 540.8, 541.2, 551.4):
        b.status = status_message(bridge.AGL_INVALID, t)
        now = rospy.Time.from_sec(t)
        assert not b.ready_to_fly(now)
        b.note_start_blocked(now)
    assert [name for name, _ in b.events] == ['start_blocked_body_state'] * 3
    fields = b.events[0][1]
    assert fields['body_state'] == bridge.AGL_INVALID and fields['agl'] == pytest.approx(0.491)
    assert fields['min_agl'] == 0.8 and fields['backend_reason'] == 'start_not_observed_body_free_or_agl'
    b.events.clear()
    b.status = status_message(bridge.FREE, 600.0, agl=1.05)                  # after the below-band climb
    assert b.ready_to_fly(rospy.Time.from_sec(600.0))
    b.note_start_blocked(rospy.Time.from_sec(600.0))
    assert not b.events


# ---------------------------------------------------------------------------------------------------------------
# SKID_DRONE_FLOOR_RANGE_M (unknown_ground_range) and the lower limit. A recorded goal in city, robot3, 313.56 s: 7.9 m away over
# ground nobody had measured yet, 1.13 m above the road. It was flown, and the drone passed the Go2 at the height of the Go2's ground map.
CITY_BODY, CITY_GROUND, CITY_GOAL = (117.695, -1.236, 1.748), 0.085, (125.366, 0.530, 1.213)


class CityMap(Service):
    """Ground measured within 5 m of the body; free space, except above `blocked_from`."""

    def __init__(self, min_agl, blocked_from=math.inf):
        self.min_agl, self.blocked_from = min_agl, blocked_from

    def __call__(self, header=None, snapshot_id=0, positions=()):
        state, known = [], []
        for p in positions:
            k = math.hypot(p.x - CITY_BODY[0], p.y - CITY_BODY[1]) <= 5.0
            inside = self.min_agl <= p.z - CITY_GROUND <= 5.0 if k else abs(p.z - CITY_BODY[2]) <= 5.0
            state.append(bridge.AGL_INVALID if not inside else 2 if p.z > self.blocked_from else bridge.FREE)
            known.append(k)
        return types.SimpleNamespace(snapshot_valid=True, snapshot_id=7, state=state, ground_known=known,
                                     ground_height=[CITY_GROUND if k else float('nan') for k in known])


def make_city(min_agl, floor_range, **blocked):
    b = make(cap=True, last_ground=CITY_BODY[:2] + (CITY_GROUND,), height_floor=True)
    b.min_agl, b.unknown_ground_range, b.ground_cap_stale = min_agl, floor_range, True
    b.last_ground_at, b.state_srv = rospy.Time.from_sec(313.3), CityMap(min_agl, **blocked)
    return b


@pytest.mark.parametrize('min_agl', [0.8, 1.7])
def test_the_lower_limit_does_not_reach_a_goal_farther_than_the_range(monkeypatch, min_agl):
    at(monkeypatch, 313.56)
    assert make_city(min_agl, 6.0).flyable([CITY_GOAL]) == ((CITY_GOAL, 0, False), 'free')    # 1.13 m above the road, whatever the limit


def test_with_a_range_of_10_m_the_recorded_low_goal_is_lifted(monkeypatch):
    at(monkeypatch, 313.56)
    for min_agl, height in ((0.8, 1.4), (1.7, 2.3)):                         # limit + 0.3 m + 0.3 m over unmeasured ground
        (goal, _, moved), why = make_city(min_agl, 10.0).flyable([CITY_GOAL])
        assert moved and why == 'free_above_height_floor' and goal[:2] == CITY_GOAL[:2]
        assert goal[2] - CITY_GROUND == pytest.approx(height)
    b = make_city(1.7, 10.0)
    high = CITY_GOAL[:2] + (4.5,)                                            # only the lower end: no cap beyond 5 m, as before
    assert b.flyable([high]) == ((high, 0, False), 'free')
    beyond = (CITY_BODY[0] + 10.5, CITY_BODY[1], 1.213)
    assert b.flyable([beyond]) == ((beyond, 0, False), 'free')


def test_a_low_goal_with_no_free_place_above_the_limit_is_left_for_a_nearer_one(monkeypatch):
    at(monkeypatch, 313.56)
    near = (CITY_BODY[0] + 3.0, CITY_BODY[1], 1.213)                         # measured ground: lifted to limit + 0.3 m
    b = make_city(1.7, 10.0, blocked_from=2.2)                               # something hangs 2.1 m above the road
    (goal, i, moved), why = b.flyable([CITY_GOAL, near])
    assert i == 1 and moved and goal[2] - CITY_GROUND == pytest.approx(2.0)
    assert b.flyable([CITY_GOAL])[0] is None
