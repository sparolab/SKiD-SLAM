"""The decisions gbplanner_robot_bridge.py takes differently with ART Planner as the navigation layer
(~art_navigation, SKID_NAV=art). Needs rospy to import the bridge; no ROS master.

    python3 -m pytest -p no:cacheprovider exploration/ros1/skid_exploration/test/test_gbplanner_bridge_art.py
"""
import os
import sys

import pytest

sys.dont_write_bytecode = True
pytest.importorskip('rospy')
pytest.importorskip('trajectory_msgs')
sys.path.insert(0, os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', 'scripts'))
import gbplanner_robot_bridge as bridge  # noqa: E402


def test_waypoint_is_the_lookahead_point_by_default_and_the_path_end_with_art():
    assert bridge.art_waypoint_index(50, 20, False) == 20
    assert bridge.art_waypoint_index(50, 49, False) == 49
    assert bridge.art_waypoint_index(50, 20, True) == 49
    assert bridge.art_waypoint_index(1, 0, True) == 0


def test_unreachable_only_for_the_waypoint_that_was_sent():
    target = (4.0, 2.0, 0.4)
    status = {'state': 'UNREACHABLE', 'unreachable': True, 'goal': [4.1, 2.2, 0.4], 'reason': 'invalid_goal'}
    assert bridge.art_unreachable(status, target)
    # HOLD hides the state, the field says it
    assert bridge.art_unreachable(dict(status, state='HOLD'), target)
    assert not bridge.art_unreachable(dict(status, unreachable=False), target)
    assert not bridge.art_unreachable(dict(status, goal=[6.0, 2.0, 0.4]), target)      # an older waypoint
    assert not bridge.art_unreachable(dict(status, goal=None), target)
    assert not bridge.art_unreachable(dict(status, goal=['a', 'b']), target)
    assert bridge.art_unreachable(dict(status, last_failure='no_solution'), target)
    assert not bridge.art_unreachable(dict(status, last_failure='timeout'), target)     # ART does not answer
    assert not bridge.art_unreachable(None, target)
    assert not bridge.art_unreachable(status, None)
    assert not bridge.art_unreachable({'state': 'FOLLOWING', 'unreachable': False, 'goal': [4.0, 2.0, 0.4]}, target)


def walked(way_back, points):
    for p in points:
        way_back.record(p)


def test_still_at_the_place_after_asking_again_the_robot_goes_back_along_its_own_way():
    r = bridge.WayBack(back_m=3.0, after_s=30.0, timeout_s=60.0, no_path_s=10.0)
    walked(r, [(0.1 * i, 0.0) for i in range(101)])                  # 10 m east, a track point every 0.5 m
    assert len(r.track) == 21 and r.track[-1] == pytest.approx((10.0, 0.0))
    pose = (10.2, 0.3)                                               # where it does not get on
    assert r.step(100.0, pose) == (None, None)                       # nobody asked: nothing
    r.asked_again(100.0, pose)
    r.path_arrived(0.0)                                              # PCI's answer to the stop: not a path
    r.path_arrived(6.9)                                              # the planner has a path
    r.asked_again(114.0, pose)                                       # ... ART refuses it: the wait is not restarted
    r.path_arrived(7.2)
    assert r.step(129.0, pose) == (None, None)
    target, event = r.step(130.5, pose)                              # 30 s and still there
    assert event == 'start' and target == pytest.approx((7.0, 0.0)) and r.count == 1 and not r.for_path
    assert r.track[-1] == pytest.approx((7.0, 0.0))                  # the track is cut back to the target
    r.path_arrived(8.0)                                              # another path over the same place: ignored
    walked(r, [(9.0, 0.2), (8.0, 0.1)])                              # the way back is not recorded
    assert r.track[-1] == pytest.approx((7.0, 0.0))
    assert r.step(140.0, (8.0, 0.1)) == (pytest.approx((7.0, 0.0)), None)
    assert r.step(150.0, (7.4, 0.1)) == (None, 'reached')            # there: the caller asks the planner again
    assert r.step(155.0, (7.4, 0.1)) == (None, None)
    target, event = r.step(160.5, (7.4, 0.1))                        # no path from there for 10 s: 3 m farther back
    assert event == 'start' and target == pytest.approx((4.0, 0.0)) and r.count == 2 and r.for_path


def test_no_path_from_the_planner_the_robot_goes_back_until_one_comes():
    r = bridge.WayBack(back_m=3.0, after_s=30.0, timeout_s=60.0, no_path_s=10.0)
    walked(r, [(0.1 * i, 0.0) for i in range(101)])
    r.asked_again(0.0, (10.0, 0.0))
    r.path_arrived(0.0)
    assert r.step(9.0, (10.0, 0.0)) == (None, None)
    target, event = r.step(10.5, (10.0, 0.0))
    assert event == 'start' and target == pytest.approx((7.0, 0.0)) and r.for_path
    assert r.step(14.0, (9.4, 0.0)) == (pytest.approx((7.0, 0.0)), None)
    r.path_arrived(5.3)                                              # the planner has a way from here
    assert r.step(14.2, (9.4, 0.0)) == (None, None) and r.target is None and r.waiting is None
    walked(r, [(9.4, 0.0), (9.4, 0.6)])                              # recording goes on
    assert r.track[-1] == pytest.approx((9.4, 0.6))


def test_the_wait_ends_when_the_robot_gets_away():
    r = bridge.WayBack(back_m=3.0, after_s=30.0, timeout_s=60.0)
    walked(r, [(0.1 * i, 0.0) for i in range(101)])
    r.asked_again(0.0, (10.0, 0.0))
    r.path_arrived(4.0)
    assert r.step(20.0, (10.3, 0.9)) == (None, None) and r.waiting is not None     # 0.95 m: still there
    assert r.step(25.0, (10.6, 0.9)) == (None, None) and r.waiting is None         # 1.08 m: away
    assert r.step(40.0, (10.6, 0.9)) == (None, None)
    r.asked_again(50.0, (10.6, 0.9))
    assert r.step(40.0, (10.6, 0.9)) == (None, None) and r.waiting is None         # clock set back: forgotten


def test_way_back_gives_up_after_its_time_and_is_off_with_zero():
    r = bridge.WayBack(back_m=3.0, after_s=30.0, timeout_s=60.0, no_path_s=10.0)
    walked(r, [(0.1 * i, 0.0) for i in range(101)])
    r.asked_again(0.0, (10.0, 0.0))
    r.path_arrived(4.0)
    assert r.step(30.0, (10.0, 0.0))[1] == 'start'
    r.asked_again(31.0, (10.0, 0.0))                                 # a request on the way back changes nothing
    assert r.step(89.0, (9.8, 0.0))[1] is None
    assert r.step(90.5, (9.8, 0.0)) == (None, 'timeout')             # did not get back either: ask again from here
    assert r.waiting == [90.5, 9.8, 0.0, False]
    short = bridge.WayBack(back_m=3.0, after_s=30.0, timeout_s=60.0, no_path_s=10.0)
    walked(short, [(0.0, 0.0), (0.5, 0.0), (1.0, 0.0)])
    short.asked_again(0.0, (1.2, 0.0))
    assert short.step(11.0, (1.2, 0.0)) == (None, 'no_track') and short.waiting is None
    off = bridge.WayBack(back_m=0.0, after_s=30.0, timeout_s=60.0)
    walked(off, [(0.1 * i, 0.0) for i in range(101)])
    off.asked_again(0.0, (10.0, 0.0))
    assert off.waiting is None and off.step(100.0, (10.0, 0.0)) == (None, None)


def test_an_rssi_arrival_ends_what_the_way_back_had_pending():
    # the bridge calls clear() when the return to the arrival point or the hold at the anchor ends
    r = bridge.WayBack(back_m=3.0, after_s=30.0, timeout_s=60.0, no_path_s=10.0)
    walked(r, [(0.1 * i, 0.0) for i in range(101)])
    r.asked_again(0.0, (10.0, 0.0))
    r.clear()
    assert r.step(100.0, (10.0, 0.0)) == (None, None)               # the long stay is not "did not leave the place"
    r.asked_again(100.0, (10.0, 0.0))
    assert r.step(111.0, (10.0, 0.0))[1] == 'start'
    r.clear()                                                       # and a way back under way is dropped
    assert r.target is None and r.step(112.0, (10.0, 0.0)) == (None, None)
    assert len(r.track) > 0                                         # the track stays


def test_closed_place_as_a_rectangle_for_the_planner():
    # the adapter's three discs for a robot at (1, 2) heading +y: 1.6 m ahead, 1.2 m to either side, radius 0.7
    discs = [(1.0, 3.6, 0.7), (-0.2, 3.6, 0.7), (2.2, 3.6, 0.7)]
    corners = bridge.untraversable_rectangle(discs, (1.0, 2.0), 1.1)
    xs, ys = sorted(c[0] for c in corners), sorted(c[1] for c in corners)
    assert xs == pytest.approx([-0.9, -0.9, 2.9, 2.9]) and ys == pytest.approx([3.1, 3.1, 4.3, 4.3])
    # the near side keeps clear_m from the robot (the body centre, 0.25 m behind the pose the discs were set from)
    near = sorted(c[1] for c in bridge.untraversable_rectangle(discs, (1.0, 2.0), 1.4))
    assert near == pytest.approx([3.4, 3.4, 4.3, 4.3])
    # ground the robot has walked on is not inside what it reports
    assert not bridge.walked_inside(corners, [(1.0, 0.0), (1.0, 2.0), (1.0, 3.0), (3.0, 3.6), (1.0, 4.4)])
    assert bridge.walked_inside(corners, [(1.0, 0.0), (2.0, 3.5)])
    assert not bridge.walked_inside(corners, [])
    # one disc only (block_side_m 0), robot heading 45 degrees
    d = 1.6 / 2 ** 0.5
    (ax, ay), (bx, by), (cx, cy), (dx, dy) = bridge.untraversable_rectangle([(d, d, 0.7)], (0.0, 0.0), 1.1)
    assert ((ax - bx) ** 2 + (ay - by) ** 2) ** 0.5 == pytest.approx(1.2)     # 1.1 to 2.3 m ahead
    assert ((bx - cx) ** 2 + (by - cy) ** 2) ** 0.5 == pytest.approx(1.4)     # 0.7 m to either side
    assert ((ax + bx + cx + dx) / 4, (ay + by + cy + dy) / 4) == pytest.approx((1.7 / 2 ** 0.5, 1.7 / 2 ** 0.5))
    assert bridge.walked_inside([(ax, ay), (bx, by), (cx, cy), (dx, dy)], [(1.2, 1.2)])
    assert bridge.untraversable_rectangle([], (0.0, 0.0), 1.1) is None
    assert bridge.untraversable_rectangle([(1.0, 0.0, 0.3)], (0.0, 0.0), 1.2) is None      # nothing left beyond 1.2 m


# ---- after the three-robot run ih1: the robot in a hollow it does not climb out of

def test_way_back_is_not_given_the_point_it_failed_to_reach_again():
    r = bridge.WayBack(back_m=3.0, after_s=30.0, timeout_s=60.0, no_path_s=10.0, no_repeat=True)
    old = bridge.WayBack(back_m=3.0, after_s=30.0, timeout_s=60.0, no_path_s=10.0)
    for w in (r, old):
        walked(w, [(0.5 * i, 0.0) for i in range(41)])          # 20 m straight
    pose = (20.0, 0.0, 0.0, 0.0)
    for w in (r, old):
        w.asked_again(0.0, pose)
        assert w.step(10.5, pose) == ((17.0, 0.0), 'start')
        assert w.step(71.0, pose) == (None, 'timeout')          # the robot did not move
        # the bridge asks the planner again; still no path
    assert old.step(82.0, pose) == ((17.0, 0.0), 'start')       # before: the same point
    target, what = r.step(82.0, pose)
    assert what == 'start' and target == (14.0, 0.0)            # back_m beyond the failed one
    assert r.step(143.0, pose) == (None, 'timeout')
    assert r.step(154.0, pose) == ((11.0, 0.0), 'start')
    # a point that was reached is not marked
    r2 = bridge.WayBack(back_m=3.0, after_s=30.0, timeout_s=60.0, no_path_s=10.0, no_repeat=True)
    walked(r2, [(0.5 * i, 0.0) for i in range(41)])
    r2.asked_again(0.0, pose)
    assert r2.step(10.5, pose)[1] == 'start'
    assert r2.step(30.0, (17.2, 0.0, 0.0, 0.0)) == (None, 'reached') and r2.failed == []
    # nothing left of the track: no way back, and it says so
    short = bridge.WayBack(back_m=3.0, after_s=30.0, timeout_s=60.0, no_path_s=10.0, no_repeat=True)
    walked(short, [(0.5 * i, 0.0) for i in range(9)])           # 4 m
    at = (4.0, 0.0, 0.0, 0.0)
    short.asked_again(0.0, at)
    assert short.step(10.5, at) == ((1.0, 0.0), 'start')
    assert short.step(71.0, at) == (None, 'timeout')
    assert short.step(82.0, at) == (None, 'no_track')


def test_stuck_numbers_are_the_adapters_stuck_events():
    status = {'blocks': [[1.0, 0.0, 0.7, 4, 'stuck'], [1.0, 1.2, 0.7, 4, 'stuck'], [3.0, 0.0, 0.5, 5, 'slope'],
                         [5.0, 0.0, 0.7, 6]]}
    assert bridge.stuck_numbers(status) == {4, 6}
    assert bridge.stuck_numbers({}) == set() and bridge.stuck_numbers(None) == set()
    assert bridge.stuck_numbers({'blocks': [['a']]}) == set()


def test_refused_goal_becomes_an_area_for_the_planner_only_when_the_refusal_is_about_the_goal():
    pose = (0.0, 0.0, 0.4, 0.0)
    status = {'state': 'UNREACHABLE', 'unreachable': True, 'goal': [6.0, 0.0, 0.4], 'reason': 'invalid_goal'}
    corners, why = bridge.refused_goal_rectangle(status, (6.0, 0.0, 0.4), pose, 0.35, 1.1)
    assert why is None
    xs, ys = [c[0] for c in corners], [c[1] for c in corners]
    assert min(xs) == pytest.approx(5.65) and max(xs) == pytest.approx(6.35)
    assert min(ys) == pytest.approx(-0.35) and max(ys) == pytest.approx(0.35)
    for reason in ('no_solution', 'no_known_ground', 'cross_slope'):
        assert bridge.refused_goal_rectangle(dict(status, reason=reason), (6.0, 0.0, 0.4), pose, 0.35, 1.1)[0]
    # the robot's own place, or the planner not answering: nothing about the goal
    for reason in ('invalid_start', 'timeout', 'stuck', None):
        assert bridge.refused_goal_rectangle(dict(status, reason=reason), (6.0, 0.0, 0.4), pose, 0.35, 1.1) == \
            (None, 'reason')
    # a place closed after a stuck event is reported itself; the refusal may be its doing
    closed = dict(status, blocks=[[1.6, 0.0, 0.7, 3, 'stuck']])
    assert bridge.refused_goal_rectangle(closed, (6.0, 0.0, 0.4), pose, 0.35, 1.1) == (None, 'closed_place_active')
    # a pose closed for its slope does not stand in the way
    assert bridge.refused_goal_rectangle(dict(status, blocks=[[1.6, 0.0, 0.5, 3, 'slope']]), (6.0, 0.0, 0.4),
                                         pose, 0.35, 1.1)[0]
    # the robot's own place stays open: of a goal nearer than clear_m nothing is left (under 0.2 m), one just
    # beyond is cut at clear_m
    assert bridge.refused_goal_rectangle(status, (0.9, 0.0, 0.4), pose, 0.35, 1.1) == (None, 'too_near')
    corners, _ = bridge.refused_goal_rectangle(status, (1.3, 0.0, 0.4), pose, 0.35, 1.1)
    assert min(c[0] for c in corners) == pytest.approx(1.1)
    # turned to the line from the robot
    corners, _ = bridge.refused_goal_rectangle(status, (0.0, 6.0, 0.4), pose, 0.35, 1.1)
    assert min(c[1] for c in corners) == pytest.approx(5.65) and max(c[0] for c in corners) == pytest.approx(0.35)


def test_trapped_after_three_failures_in_one_place_and_not_before():
    w = bridge.TrapWatch(failures=3, radius_m=3.0, retry_s=120.0)
    at = (10.0, 5.0, 0.4, 0.0)
    assert w.step(0.0, at) is None
    w.failure(at, 'stuck')
    assert w.step(1.0, at) is None
    w.failure((11.0, 5.5, 0.4, 0.0), 'stuck')
    assert w.step(25.0, (11.0, 5.5, 0.4, 0.0)) is None and not w.trapped
    w.failure((10.5, 4.0, 0.4, 0.0), 'way_back_timeout')
    assert w.step(90.0, (10.5, 4.0, 0.4, 0.0)) == 'trapped'
    assert w.trapped and w.holding and w.count == 1
    assert w.step(91.0, at) is None and w.holding               # held, nothing new
    # one more attempt when the adapter's closed places have expired; it fails: held again, still trapped
    assert w.step(210.5, at) == 'retry' and w.trapped and not w.holding
    assert w.step(215.0, at) is None
    w.failure(at, 'stuck')
    assert w.step(230.0, at) == 'hold' and w.holding and w.count == 1
    assert w.step(349.0, at) is None and w.step(350.5, at) == 'retry'
    # this time the robot gets out
    assert w.step(360.0, (12.0, 5.0, 0.4, 0.0)) is None and w.trapped
    assert w.step(370.0, (13.5, 5.0, 0.4, 0.0)) == 'left'
    assert not w.trapped and not w.holding and w.place is None and w.kinds == []
    assert w.step(371.0, (13.5, 5.0, 0.4, 0.0)) is None


def test_failures_in_different_places_do_not_add_up_and_zero_is_off():
    w = bridge.TrapWatch(failures=3, radius_m=3.0, retry_s=120.0)
    w.failure((0.0, 0.0, 0.0, 0.0), 'stuck')
    assert w.step(1.0, (0.0, 0.0, 0.0, 0.0)) is None
    w.failure((1.0, 0.0, 0.0, 0.0), 'stuck')
    assert w.step(20.0, (1.0, 0.0, 0.0, 0.0)) is None
    assert w.step(60.0, (5.0, 0.0, 0.0, 0.0)) is None and w.place is None     # it walked on
    w.failure((20.0, 0.0, 0.0, 0.0), 'stuck')
    assert w.step(200.0, (20.0, 0.0, 0.0, 0.0)) is None and w.kinds == ['stuck']
    # a failure reported from another place before step() saw the robot leave starts a new series
    w.failure((40.0, 0.0, 0.0, 0.0), 'stuck')
    assert w.place == (40.0, 0.0) and w.kinds == ['stuck']
    # held without retries
    never = bridge.TrapWatch(failures=2, radius_m=3.0, retry_s=0.0)
    never.failure((0.0, 0.0), 'stuck')
    never.failure((0.0, 0.0), 'stuck')
    assert never.step(5.0, (0.0, 0.0)) == 'trapped'
    assert never.step(5000.0, (0.0, 0.0)) is None and never.holding
    off = bridge.TrapWatch(failures=0, radius_m=3.0, retry_s=120.0)
    for _ in range(10):
        off.failure((0.0, 0.0), 'stuck')
    assert off.step(100.0, (0.0, 0.0)) is None and not off.trapped


def test_the_ih1_sequence_is_called_trapped_at_the_third_failure():
    # stuck 353.9 s and 377.4 s, way back given up 444.2 s, all within 2 m (map frame of that run)
    w = bridge.TrapWatch(failures=3, radius_m=3.0, retry_s=120.0)
    w.failure((49.31, 15.74), 'stuck')
    assert w.step(354.0, (49.31, 15.74)) is None
    w.failure((49.41, 16.66), 'stuck')
    assert w.step(377.6, (49.41, 16.66)) is None
    w.failure((47.89, 15.69), 'way_back_timeout')
    assert w.step(444.2, (47.89, 15.69)) == 'trapped'


def test_waypoints_refused_in_a_row_where_the_robot_stands_make_it_trapped():
    """A robot enclosed by ground ART does not plan over does not walk: no stuck event, no way back. Every goal
    the planner chooses is refused. Counted with refusals=True only (~trapped_refusals)."""
    w = bridge.TrapWatch(failures=3, radius_m=3.0, retry_s=120.0, refusals=True)
    for i, t in enumerate((100.0, 115.0, 130.0)):
        assert w.step(t - 1.0, (5.0, 5.0)) is None
        w.failure((5.0 + 0.1 * i, 5.0), 'refused')
    assert w.step(130.5, (5.2, 5.0)) == 'trapped' and w.kinds == ['refused'] * 3
    assert w.step(250.5, (5.2, 5.0)) == 'retry'
    w.failure((5.2, 5.0), 'refused')                    # the attempt: refused again
    assert w.step(263.0, (5.2, 5.0)) == 'hold'
    assert w.step(300.0, (9.0, 5.0)) == 'left' and w.refused_at is None


def test_refusals_count_only_in_a_row_and_are_off_by_default():
    w = bridge.TrapWatch(failures=3, radius_m=3.0, retry_s=120.0, refusals=True)
    w.failure((0.0, 0.0), 'refused')
    w.failure((0.3, 0.0), 'refused')
    assert w.step(30.0, (0.3, 0.0)) is None
    # the robot walked 1.5 m to a goal ART accepted, then a waypoint is refused there: one refusal, not three
    w.failure((1.8, 0.0), 'refused')
    assert w.kinds == ['refused'] and w.step(60.0, (1.8, 0.0)) is None
    # a stuck event is kept when refusals are dropped
    w = bridge.TrapWatch(failures=3, radius_m=3.0, retry_s=120.0, refusals=True)
    w.failure((0.0, 0.0), 'stuck')
    w.failure((0.2, 0.0), 'refused')
    w.failure((1.6, 0.0), 'refused')
    assert w.kinds == ['stuck', 'refused'] and w.place == (0.0, 0.0)
    w.failure((1.7, 0.0), 'refused')
    assert w.step(90.0, (1.7, 0.0)) == 'trapped'        # a stuck event and two refusals in a row, one place
    off = bridge.TrapWatch(failures=3, radius_m=3.0, retry_s=120.0)      # the default: refusals do not count
    for _ in range(5):
        off.failure((0.0, 0.0), 'refused')
    assert off.step(100.0, (0.0, 0.0)) is None and off.kinds == []
    off.failure((0.0, 0.0), 'stuck'); off.failure((0.1, 0.0), 'stuck'); off.failure((0.2, 0.0), 'way_back_timeout')
    assert off.step(140.0, (0.2, 0.0)) == 'trapped' and 'refused' not in off.kinds


class _Pub:
    def __init__(self):
        self.sent = []

    def publish(self, msg):
        self.sent.append(msg)


def _bare_bridge():
    """A Bridge without ROS connections: only what trap_step and report_refused_goal touch."""
    import threading
    b = bridge.Bridge.__new__(bridge.Bridge)
    b.robot, b.offset_x, b.lock = 'robot2', 0.25, threading.Lock()
    b.trap, b.trap_seen, b.trap_point = bridge.TrapWatch(3, 3.0, 120.0), set(), None
    b.way_back = bridge.WayBack(3.0, 30.0, 60.0, 10.0, no_repeat=True)
    b.art_status, b.path, b.cum, b.idx = None, [(1.0, 0.0, 0.0)], [0.0], 0
    b.started, b.next_call, b.last_activity, b.failed_at = True, None, None, None
    b.trapped_pub, b.waypoint_pub, b.area_pub = _Pub(), _Pub(), _Pub()
    b.events, b.calls = [], []
    b.event = lambda name, **fields: b.events.append((name, fields))
    b.call = lambda proxy, name: b.calls.append(name)
    b.stop_srv = None
    b.report_refused, b.refused_half, b.report_clear, b.walked, b.map_frame = True, 0.35, 1.1, [], 'robot2/map'
    return b


def test_bridge_holds_and_announces_a_trapped_robot_and_takes_it_back_when_it_leaves():
    rospy = pytest.importorskip('rospy')
    b = _bare_bridge()
    pose = (10.0, 5.0, 0.4, 0.0)

    def status(numbers):
        return ({'blocks': [[11.6, 5.0, 0.7, n, 'stuck'] for n in numbers]}, rospy.Time(1.0))
    b.art_status = status([1])
    assert not b.trap_step(rospy.Time(100.0), pose)
    assert not b.trap_step(rospy.Time(100.2), pose)            # the same event is counted once
    b.art_status = status([1, 2])
    assert not b.trap_step(rospy.Time(130.0), pose)
    b.trap.failure(pose, 'way_back_timeout')                   # as step() does at a way back's timeout
    assert b.trap_step(rospy.Time(190.0), pose)
    assert b.calls == ['stop'] and b.path == [] and [m.data for m in b.trapped_pub.sent] == [True]
    assert b.events[-1][0] == 'trapped' and b.events[-1][1]['failures'] == ['stuck', 'stuck', 'way_back_timeout']
    wp = b.waypoint_pub.sent[-1].point
    assert (wp.x, wp.y) == pytest.approx((10.25, 5.0))         # held at its own place (the LiDAR's)
    assert b.trap_step(rospy.Time(191.0), pose) and len(b.waypoint_pub.sent) == 2 and b.calls == ['stop']
    # the attempt after retry_s: the planner is asked again, the announcement stays
    assert b.trap_step(rospy.Time(311.0), pose)
    assert b.events[-1][0] == 'trapped_retry' and b.started is False and [m.data for m in b.trapped_pub.sent] == [True]
    b.started = True
    assert not b.trap_step(rospy.Time(312.0), pose)
    # it walks away during the attempt: announcement taken back, the planner (running) is left alone
    assert not b.trap_step(rospy.Time(340.0), (14.0, 5.0, 0.4, 0.0))
    assert [m.data for m in b.trapped_pub.sent] == [True, False] and b.events[-1][0] == 'trapped_left'
    assert b.started is True and b.calls == ['stop']


def test_bridge_reports_a_refused_goal_once_unless_walked_on():
    rospy = pytest.importorskip('rospy')
    b = _bare_bridge()
    pose = (0.0, 0.0, 0.4, 0.0)
    status = {'unreachable': True, 'goal': [6.0, 0.0, 0.4], 'reason': 'invalid_goal'}
    b.report_refused_goal(rospy.Time(10.0), pose, status, (6.0, 0.0, 0.4))
    assert len(b.area_pub.sent) == 1 and b.events[-1][0] == 'refused_goal_reported'
    assert b.area_pub.sent[0].header.frame_id == 'robot2/map' and len(b.area_pub.sent[0].polygon.points) == 4
    b.walked = [(6.1, 0.1)]
    b.report_refused_goal(rospy.Time(20.0), pose, status, (6.0, 0.0, 0.4))
    assert len(b.area_pub.sent) == 1 and b.events[-1] == ('refused_goal_not_reported',
                                                           {'wp': [6.0, 0.0], 'why': 'walked', 'reason': 'invalid_goal'})
    b.walked, b.report_refused = [], False
    b.report_refused_goal(rospy.Time(30.0), pose, status, (6.0, 0.0, 0.4))
    assert len(b.area_pub.sent) == 1 and len(b.events) == 2    # off: nothing, as before



def test_refused_goal_reported_while_a_stuck_place_is_closed_with_the_goal_fix():
    """SKID_ART_GOAL_FIX (report_refused_while_closed): run 9H8WLh's refusal at 156.4 s, robot at (3.29, -1.69)
    heading 1.225 rad, goal (3.904, -0.421), the place closed after the stuck event at 135.7 s."""
    pose = (3.291, -1.692, 0.395, 0.0, 0.0, 1.225)
    status = {'state': 'UNREACHABLE', 'unreachable': True, 'goal': [3.904, -0.421, 0.004], 'reason': 'no_known_ground',
              'blocks': [[4.97, -1.74, 0.7, 2, 'stuck']]}
    assert bridge.refused_goal_rectangle(status, (3.904, -0.421, 0.004), pose, 0.35, 1.1) == (None, 'closed_place_active')
    corners, why = bridge.refused_goal_rectangle(status, (3.904, -0.421, 0.004), pose, 0.35, 1.1, while_closed=True)
    assert why is None and corners is not None and len(corners) == 4


def test_no_valid_goal_is_a_goal_refusal():
    assert 'no_valid_goal' in bridge.GOAL_REFUSALS


# ------------------------------------------------------------- SKID_ANYMAL_NAV_FIX: GoalCommit (F1)
def _commit():
    return bridge.GoalCommit(0.232, 0.299, 10.0)


def test_kept_goal_holds_newer_path_ends_until_it_is_reached():
    """A recorded run 42.4-50.4 s: goal 11 (4.18, -0.57) 1.07 m behind-right of the robot at (4.20, 0.49) heading
    0.77 rad; the next ends came at once on the other side. They are held until the robot is within reach_m."""
    c = _commit()
    pose = (4.20, 0.49, 0.4, 0.77)
    wp, what = c.step(42.4, pose, (4.18, -0.57, 0.0), 1.07)
    assert wp == (4.18, -0.57, 0.0) and what[0] == 'start'
    # limit: 1.07 / 0.232 + turn / 0.299 + 10
    turn = abs(math_wrap(math.atan2(-0.57 - 0.49, 4.18 - 4.20) - 0.77))
    assert what[1]['limit_s'] == pytest.approx(1.07 / 0.232 + turn / 0.299 + 10.0, abs=0.1)
    for k, end in enumerate([(4.69, 0.73, 0.0), (4.78, 0.80, 0.0), (4.70, 0.73, 0.0)]):
        wp, what = c.step(42.6 + 0.2 * k, pose, end, 0.8)
        assert wp == (4.18, -0.57, 0.0) and what is None
    assert c.held == 3
    # a new end within 0.3 m of the kept goal is the same goal: sent as it is
    wp, _ = c.step(43.4, pose, (4.20, -0.45, 0.0), 1.0)
    assert wp == (4.20, -0.45, 0.0) and c.goal == (4.18, -0.57, 0.0)
    # reached (robot within 0.35 m): the newest end goes out and is kept from now on
    wp, what = c.step(43.6, (4.10, -0.30, 0.4, -1.5), (4.69, 0.73, 0.0), 0.9)
    assert what[0] == 'reached' and what[1]['held'] == 3 and wp == (4.69, 0.73, 0.0) and c.goal == (4.69, 0.73, 0.0)


def test_kept_goal_ends_on_art_reached_unreachable_or_its_deadline():
    c = _commit()
    pose = (0.0, 0.0, 0.4, 0.0)
    c.step(10.0, pose, (2.0, 0.0, 0.0), 2.0)                  # limit 2 / 0.232 + 0 + 10 = 18.6 s
    status = {'state': 'REACHED', 'goal': [2.0, 0.1, 0.0], 'unreachable': False}
    wp, what = c.step(11.0, pose, (5.0, 5.0, 0.0), 7.0, status)
    assert what[0] == 'reached' and wp == (5.0, 5.0, 0.0)
    status = {'state': 'UNREACHABLE', 'goal': [5.0, 5.0, 0.0], 'unreachable': True, 'last_failure': 'no_solution'}
    wp, what = c.step(11.2, pose, (-3.0, 0.0, 0.0), 3.0, status)
    assert what[0] == 'unreachable' and wp == (-3.0, 0.0, 0.0)
    # deadline: 3 / 0.232 + pi / 0.299 + 10 = 33.4 s after 11.2 s
    for k in range(1, 330):                                     # path cycles every 0.1 s, newer ends held back
        wp, what = c.step(11.2 + 0.1 * k, pose, (9.0, 9.0, 0.0), 1.0)
        assert what is None and wp == (-3.0, 0.0, 0.0)
    wp, what = c.step(44.8, pose, (9.0, 9.0, 0.0), 1.0)
    assert what[0] == 'deadline' and wp == (9.0, 9.0, 0.0)


def test_a_finished_goal_is_not_kept_again_and_a_gap_ends_the_commitment():
    c = _commit()
    pose = (0.0, 0.0, 0.4, 0.0)
    c.step(0.0, pose, (1.0, 0.0, 0.0), 1.0)
    wp, what = c.step(1.0, (0.9, 0.0, 0.4, 0.0), (1.0, 0.0, 0.0), 0.1)
    assert what[0] == 'reached' and c.goal is None
    wp, what = c.step(1.2, (0.9, 0.0, 0.4, 0.0), (1.1, 0.0, 0.0), 0.1)   # the same goal again: sent, not kept
    assert wp == (1.1, 0.0, 0.0) and what is None and c.goal is None
    c.step(2.0, pose, (0.0, 3.0, 0.0), 3.0)
    assert c.goal == (0.0, 3.0, 0.0)
    # 1.5 s without a path cycle (the way back drove): the commitment is gone, the new end is taken
    wp, what = c.step(3.5, pose, (3.0, 0.0, 0.0), 3.0)
    assert wp == (3.0, 0.0, 0.0) and what[0] == 'start'
    c.clear()                                                   # a planner restart
    assert c.goal is None


def test_the_bridge_reads_the_switch():
    rospy = pytest.importorskip('rospy')
    import types
    values = {'~robot': 'robot2', '~art_navigation': True}
    orig = (bridge.rospy.get_param, bridge.rospy.Publisher, bridge.rospy.ServiceProxy, bridge.rospy.Subscriber,
            bridge.rospy.Timer)
    try:
        bridge.rospy.get_param = lambda name, default=None: values.get(name, default)
        bridge.rospy.Publisher = bridge.rospy.ServiceProxy = lambda *a, **k: _Pub()
        bridge.rospy.Subscriber = bridge.rospy.Timer = lambda *a, **k: None
        assert bridge.Bridge().commit is None                          # default off: as before
        values['~anymal_nav_fix'] = True
        b = bridge.Bridge()
        assert isinstance(b.commit, bridge.GoalCommit) and b.commit.speed == pytest.approx(0.232)
    finally:
        (bridge.rospy.get_param, bridge.rospy.Publisher, bridge.rospy.ServiceProxy, bridge.rospy.Subscriber,
         bridge.rospy.Timer) = orig


import math  # noqa: E402


def math_wrap(a):
    return math.atan2(math.sin(a), math.cos(a))
