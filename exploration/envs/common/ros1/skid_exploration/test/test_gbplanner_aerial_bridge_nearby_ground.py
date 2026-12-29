"""SKID_DRONE_NEARBY_GROUND=on in the drone's bridge (gbplanner_aerial_bridge.py goal_heights, flyable_in_range, ready_to_fly)
and in its arrival level (rssi_aerial_arrival_level.py): the heights of goals over and behind a car, when the planner may
start, and which ground the level counts from. The code tested is the real one; the flight layer's answers are made here:
a road at z 0, an object of a given height for 4 <= x < 9, ground known within 6 m of what the drone has measured, and
the limits 1.7 to 5.0 m (as HeightRange in observed_map.h gives them). Needs rospy and the workspace's messages; no ROS master.

    python3 -m pytest -p no:cacheprovider test_gbplanner_aerial_bridge_nearby_ground.py   (in this folder)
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
import rssi_aerial_arrival_level as arrival  # noqa: E402

MIN_AGL, MAX_AGL = 1.7, 5.0
UNKNOWN, FREE, OCCUPIED, AGL_INVALID = 0, 1, 2, 3
HALF_HEIGHT = 0.27


class FlightLayer:
    """query_state of the flight layer over a road with one object on it. `top_seen`: its top is measured (else only its side is,
    and whatever stands there blocks the space it fills). `blocked`: (z from, z to) blocks everywhere besides."""

    def __init__(self, top=2.8, top_seen=True, known_until=math.inf, measured_until=math.inf, blocked=None, body=(0.0, 0.0, 3.0), exception=False):
        self.top, self.top_seen, self.blocked, self.body, self.exception = top, top_seen, blocked, body, exception
        self.known_until, self.measured_until, self.queries = known_until, measured_until, []

    def wait_for_service(self, timeout=None):
        return True

    def over(self, x):
        return 4.0 <= x < 9.0

    def free(self, x, low, high):
        if self.over(x) and low < self.top:
            return False
        return self.blocked is None or high < self.blocked[0] or low > self.blocked[1]

    def __call__(self, header=None, snapshot_id=0, positions=()):
        self.queries.append([(p.x, p.y, p.z) for p in positions])
        a = types.SimpleNamespace(snapshot_valid=True, snapshot_id=7, current_body_height=self.body[2], height_exception=self.exception, state=[],
                                  ground_known=[], ground_height=[], range_known=[], range_ground=[], lowest_body_height=[], highest_body_height=[],
                                  surface_measured=[], free_below=[])
        for p in positions:
            known, on_top = p.x <= self.known_until, self.over(p.x) and self.top_seen
            low, high = (self.top if on_top else 0.0) + MIN_AGL, MAX_AGL
            inside = low - 1e-6 <= p.z <= high + 1e-6 if known else abs(p.z - self.body[2]) <= 5.0
            if self.exception and abs(p.z - self.body[2]) < 0.05:
                inside = True
            a.state.append(AGL_INVALID if not inside else FREE if self.free(p.x, p.z - HALF_HEIGHT, p.z + HALF_HEIGHT) else OCCUPIED)
            measured = known and p.x <= self.measured_until and (on_top or not self.over(p.x))
            a.ground_known.append(measured)
            a.ground_height.append((self.top if on_top else 0.0) if measured else math.nan)
            a.range_known.append(known)
            a.range_ground.append(0.0 if known else math.nan)
            a.lowest_body_height.append(low if known else math.nan)
            a.highest_body_height.append(high if known else math.nan)
            a.surface_measured.append(measured)
            a.free_below.append(self.free(p.x, p.z - MIN_AGL + 0.2, p.z))
        return a


def make(layer, last_ground=(0.0, 0.0, 0.0), last_ground_s=99.9, stale=True, measurable=3.33):
    """A bridge as in HERCULES: the ground is measurable up to 3.33 m, so goals at most 3.03 m above it."""
    b = bridge.AerialBridge.__new__(bridge.AerialBridge)
    b.events = []
    b.frame, b.state_srv, b.event = 'robot3/map', layer, lambda name, **f: b.events.append((name, f))
    b.nearby_ground = True
    b.min_agl, b.max_agl, b.agl_margin = MIN_AGL, MAX_AGL, 0.3
    b.height_floor, b.unknown_ground_range, b.unknown_ground_margin = True, 10.0, 0.3
    b.ground_cap, b.cap_agl = True, measurable
    b.ground_cap_stale, b.ground_cap_stale_age, b.ground_cap_stale_range = stale, 5.0, 5.0
    b.last_ground, b.last_ground_at = last_ground, rospy.Time.from_sec(last_ground_s)
    b.stale_logged = b.start_blocked_logged = None
    b.airborne = True
    return b


@pytest.fixture(autouse=True)
def clock(monkeypatch):
    monkeypatch.setattr(bridge.rospy.Time, 'now', staticmethod(lambda: rospy.Time.from_sec(100.0)))
    monkeypatch.setattr(arrival.rospy.Time, 'now', staticmethod(lambda: rospy.Time.from_sec(100.0)))


def height(b, x, z):
    choice, why = b.flyable([(x, 0.0, z)])
    return (None if choice is None else round(choice[0][2], 3)), why


# ---------------------------------------------------------------------------------------------------------- goal heights
def test_over_the_road_the_goals_are_those_of_the_ground_cap():
    b = make(FlightLayer())
    assert b.flyable([(2.0, 0.0, 2.4)]) == (((2.0, 0.0, 2.4), 0, False), 'free')
    assert height(b, 2.0, 4.6) == (3.03, 'free_after_height_move')
    assert height(b, 2.0, 1.0) == (2.0, 'free_after_height_move')


def test_over_a_car_a_goal_lies_between_its_top_and_the_upper_limit_and_behind_it_low_again():
    b = make(FlightLayer(top=2.4))                       # 4.1 to 5.0 m are allowed over it
    assert height(b, 6.0, 3.0) == (4.4, 'free_after_height_move')
    assert height(b, 6.0, 4.6) == (4.4, 'free_after_height_move')      # the cap counts from the road: as low as the top lets it
    b = make(FlightLayer(top=2.8))                       # 4.5 to 5.0 m: less than the margins, so the middle
    for z in (2.0, 4.9):
        assert height(b, 6.0, z) == (4.75, 'free_after_height_move')
    assert height(b, 11.0, 4.75) == (3.03, 'free_after_height_move')   # the planner's path goes on at the height over the car


def test_over_a_top_that_is_too_high_for_both_limits_there_is_no_goal():
    b = make(FlightLayer(top=3.4))
    for z in (4.0, 4.9, 6.0):
        choice, why = b.flyable([(6.0, 0.0, z)])
        assert choice is None and why.startswith('states=3')
    (goal, i, _), _ = b.flyable([(6.0, 0.0, 4.9), (2.0, 0.0, 2.5)])    # a nearer point of the path is taken
    assert (goal, i) == ((2.0, 0.0, 2.5), 1)
    assert all(z <= MAX_AGL for q in b.state_srv.queries[1::2] for _, _, z in q)


def test_over_a_surface_nobody_has_measured_the_lower_margin_is_wider():
    b = make(FlightLayer(measured_until=3.0))
    assert height(b, 2.0, 1.0)[0] == 2.0                 # measured: limit + 0.3 m
    assert height(b, 12.0, 1.0)[0] == 2.3                # not measured, but the ground around is known: 0.3 m more


def test_the_exception_of_the_cap_lifts_a_goal_to_the_upper_limit_and_no_farther():
    layer = dict(top=2.8, top_seen=False)                # seen from the side only: nothing says how high it is
    near = make(FlightLayer(**layer), last_ground=(3.0, 0.0, 0.0))
    assert height(near, 6.0, 4.9)[0] is None             # the last measured ground is near and fresh: the cap holds
    assert not make(FlightLayer(**layer), stale=False).flyable([(12.5, 0.0, 9.0)])[1].endswith('object')
    b = make(FlightLayer(**layer), last_ground=(0.0, 0.0, 0.0))
    for z in (4.75, 4.6, 6.5):                           # up to 4.7 m, whatever the planner asks
        got, why = height(b, 6.0, z)
        assert got == pytest.approx(min(z, 4.7)) and why == 'free_over_object'
    # at 4.0 m it would hang less than 1.7 m above what it has under it: the highest goal is taken instead
    assert height(b, 6.0, 4.0) == (4.7, 'free_over_object')
    b = make(FlightLayer(top=3.4, top_seen=False))       # too high: at 4.7 m there is no 1.7 m of free space below
    choice, why = b.flyable([(6.0, 0.0, 4.9)])
    assert choice is None and 'not_free_below' in why
    old = make(FlightLayer(**layer), last_ground=(5.0, 0.0, 0.0), last_ground_s=94.0)      # near, but 6 s old
    assert height(old, 6.0, 4.6) == (4.6, 'free_over_object')
    assert [n for n, _ in old.events] == ['ground_cap_stale']


def test_a_lowered_goal_that_is_free_is_taken_although_the_cap_is_stale():
    b = make(FlightLayer(), last_ground=(-20.0, 0.0, 0.0), last_ground_s=10.0)
    assert height(b, 12.0, 4.6) == (3.03, 'free_after_height_move')


def test_where_no_ground_is_known_the_last_measured_one_stands_in_as_without_the_switch():
    b = make(FlightLayer(known_until=3.0), last_ground=(9.0, 0.0, 0.0))
    assert height(b, 12.0, 4.6)[0] == 3.03               # near and fresh: the cap
    assert height(b, 12.0, 1.0)[0] == 2.3                # and the floor: limit + 0.3 + 0.3 m
    b = make(FlightLayer(known_until=3.0), last_ground=(-20.0, 0.0, 0.0), last_ground_s=10.0)
    assert height(b, 12.0, 6.2) == (6.2, 'free')         # stale: the planner's height, within 5 m of the body
    b = make(FlightLayer(known_until=3.0), last_ground=None)
    assert height(b, 12.0, 1.0) == (1.0, 'free')


def test_outside_the_range_without_a_climb_or_descent_the_present_height_is_a_goal_too():
    layer = FlightLayer(top=3.4, body=(6.0, 0.0, 4.6), exception=True, blocked=(5.0, 9.0))
    b = make(layer)
    assert height(b, 7.5, 4.75) == (4.6, 'free_after_height_move')     # along the top, as high as it is
    layer.exception = False
    assert height(b, 7.5, 4.75)[0] is None


def test_the_answer_of_the_first_query_is_used_for_the_second():
    layer = FlightLayer()
    make(layer).flyable([(2.0, 0.0, 2.4), (1.0, 0.0, 2.4)])
    assert [len(q) for q in layer.queries] == [2, 2]
    seen = []

    class Moved(FlightLayer):
        def __call__(self, **kwargs):
            seen.append(kwargs['snapshot_id'])
            return FlightLayer.__call__(self, **kwargs)
    make(Moved()).flyable([(2.0, 0.0, 2.4)])
    assert seen == [0, 7]


# ------------------------------------------------------------------------------------------------ the status of the flight layer
def status(body_state, volume_state, nearby_ground=True, over_top=False, ground=2.8, map_ready=True, z=3.6, stamp=99.9, range_ground=0.0):
    return types.SimpleNamespace(header=types.SimpleNamespace(stamp=rospy.Time.from_sec(stamp)), map_ready=map_ready, body_state=body_state,
                                 body_volume_state=volume_state, nearby_ground=nearby_ground, over_top=over_top, ground_known=True,
                                 ground_height=ground, agl=z - ground, range_known=True, range_ground=range_ground, state='HOLD',
                                 reason='start_not_observed_body_free_or_agl', body_position=types.SimpleNamespace(x=6.0, y=0.0, z=z))


def test_the_planner_may_start_while_only_the_height_is_wrong():
    b, now = make(FlightLayer()), rospy.Time.from_sec(100.0)

    def ready(*args, **kwargs):
        b.on_aerial_status(status(*args, **kwargs))
        return b.ready_to_fly(now)
    assert ready(FREE, FREE)
    assert ready(AGL_INVALID, FREE)                      # hangs too low above a car: only its height is wrong
    assert not ready(AGL_INVALID, OCCUPIED)              # something reaches into its body volume
    assert not ready(AGL_INVALID, UNKNOWN)               # or that is not known
    assert not ready(OCCUPIED, OCCUPIED) and not ready(UNKNOWN, FREE)
    assert not ready(AGL_INVALID, FREE, map_ready=False) and not ready(AGL_INVALID, FREE, stamp=97.0)
    assert not ready(AGL_INVALID, FREE, nearby_ground=False)           # the switch is off: as before


def test_a_stopped_planner_is_started_again_above_a_car_and_not_beside_a_wall():
    """As in the two runs that hung: after 30 s without movement the planner is stopped, the body rests too low above a roof."""
    calls = []
    for state, volume, nearby, started in ((AGL_INVALID, FREE, True, True), (AGL_INVALID, OCCUPIED, True, False), (AGL_INVALID, FREE, False, False)):
        b = make(FlightLayer())
        b.stuck, b.started, b.released, b.start_delay, b.next_call = False, False, True, 5.0, None
        b.lock, b.pose, b.pose_stamp, b.first_odom = bridge.threading.Lock(), (6.0, 0.0, 3.6, 0.0), rospy.Time.from_sec(99.9), rospy.Time.from_sec(1.0)
        b.path, b.cum, b.idx, b.path_seq, b.robot = [], [], 0, 3, 'robot3'
        b.bootstrap_done, b.rssi_probe, b.rssi_probe_sweep = True, False, 0.0
        b.auto_srv, b.last_activity = 'automatic_planning', None
        b.call = lambda proxy, name: calls.append(name) or True
        b.on_aerial_status(status(state, volume, nearby))
        b.step()
        assert b.started is started and calls == (['automatic_planning'] if started else []), (state, volume, nearby)
        assert [n for n, _ in b.events] == ([] if started else ['start_blocked_body_state'])
        del calls[:]


def test_the_last_measured_ground_is_never_a_roof():
    b = make(FlightLayer(), last_ground=(1.0, 0.0, 0.0), last_ground_s=90.0)
    b.on_aerial_status(status(AGL_INVALID, FREE, over_top=True))
    assert b.last_ground == (1.0, 0.0, 0.0) and b.last_ground_at == rospy.Time.from_sec(90.0)
    b.on_aerial_status(status(FREE, FREE, ground=0.1, z=2.4))
    assert b.last_ground == (6.0, 0.0, 0.1) and b.last_ground_at == rospy.Time.from_sec(99.9)


def test_while_the_way_back_is_blocked_one_line_is_written_and_not_one_at_every_small_movement():
    layer = FlightLayer(blocked=(-10.0, 10.0))
    b = make(layer)
    b.status, b.goal, b.continuous, b.own_way, b.retreating, b.stats = None, None, True, None, False, {}
    lines = lambda: [f['why'] for n, f in b.events if n == 'rf_arrival_retreat_not_flyable']  # noqa: E731
    for k in range(5):                                   # it drifts up by 3 cm between two looks, and its own height is among those asked
        layer.body = (0.0, 0.0, 3.0 + 0.03 * k)
        b.fly_retreat(rospy.Time.from_sec(100.0), layer.body + (0.0,), (2.0, 0.0, 2.4))
    assert len(lines()) == 1 and lines()[0].startswith('states=2,2;tried=')
    b.fly_retreat(rospy.Time.from_sec(100.0), layer.body + (0.0,), (2.0, 0.0, 9.0))
    assert len(lines()) == 2 and lines()[1].startswith('states=3,2;tried=')               # another reason is a new line
    assert bridge.AerialBridge.without_heights('states=2,2;tried=0:2.40:2,1:3.00:2;own_way states=3;tried=0:2.70:1') == 'states=2,2;own_way states=3'
    assert bridge.AerialBridge.without_heights('states=2;own_way no_nearer_point') == 'states=2;own_way no_nearer_point'


def test_the_same_for_the_drive_of_a_merge_verification():
    b = make(FlightLayer())
    b.verify_blocked, b.verify_idle, b.reject_restart = None, None, 30.0
    for why in ('states=2;tried=0:2.40:2', 'states=2;tried=0:2.43:2', 'states=3;tried=0:2.43:2'):
        b.verification_blocked(rospy.Time.from_sec(100.0), (0.0, 0.0, 3.0, 0.0), (2.0, 0.0, 2.4), why)
    assert [f['why'] for _, f in b.events] == ['states=2;tried=0:2.40:2', 'states=3;tried=0:2.43:2']


@pytest.mark.parametrize('nearby,ground', [(True, 0.0), (False, 2.8)])
def test_the_arrival_level_counts_the_height_from_the_ground_a_car_stands_on(nearby, ground):
    a = arrival.ArrivalLevel.__new__(arrival.ArrivalLevel)
    a.source, a.ground, a.body_z, a.status_stamp, a.ground_fresh = 'anchor_1', None, None, None, False
    a.p0, a.anchor_height, a.antenna_above_body, a.dh_ref, a.d_min, a.status_age = -30.0, 1.5, 0.0, 0.6, 1.0, 2.0
    a.count = a.passed = 0
    a.rows, a.sent = [], []
    a.write, a.pub = a.rows.append, types.SimpleNamespace(publish=a.sent.append)
    a.on_status(status(FREE, FREE, nearby_ground=nearby, over_top=nearby, z=4.8))
    a.on_sample(types.SimpleNamespace(data='{"rssi_dbm": -50.0, "source_stamp_s": 99.9}'))
    assert a.rows[0]['agl_m'] == pytest.approx(4.8 - ground) and a.passed == 0
