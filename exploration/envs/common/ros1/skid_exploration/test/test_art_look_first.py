"""SKID_ART_LOOK_FIRST in art_nav_adapter.py (core.PathView) and the ANYmal D's own body in the live obstacle check. A small
world of walls and a scan as the Livox Avia gives it (70.4 x 77.2 deg, forward, nothing nearer than 0.3 m) stand for the
simulator; a robot that turns and walks as the path follower does stands for the drive. No ROS master.

    python3 -m pytest -p no:cacheprovider envs/common/ros1/skid_exploration/test/test_art_look_first.py
"""
import math
import os
import sys
import threading

import numpy as np
import pytest

sys.dont_write_bytecode = True
sys.path.insert(0, os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', 'scripts'))
import art_nav_core as core  # noqa: E402

HEIGHT, AHEAD = 1.04, 0.25          # the ANYmal D's LiDAR above the ground and ahead of the body centre
RNG = np.random.default_rng(1)


def scan(pose, walls=(), top=2.5, shortest=0.3, count=7500):
    """Points (map frame) of one scan from pose (x, y, yaw): the ground z = 0 and walls ((x0, y0), (x1, y1)) up to top."""
    a, e = np.radians(RNG.uniform(-35.2, 35.2, count)) + pose[2], np.radians(RNG.uniform(-38.6, 38.6, count))
    ray = np.stack([np.cos(e) * np.cos(a), np.cos(e) * np.sin(a), np.sin(e)], axis=1)
    at = np.array([pose[0] + AHEAD * math.cos(pose[2]), pose[1] + AHEAD * math.sin(pose[2]), HEIGHT])
    r = np.where(ray[:, 2] < -1e-3, -HEIGHT / np.minimum(ray[:, 2], -1e-3), np.inf)
    for (x0, y0), (x1, y1) in walls:
        dx, dy = x1 - x0, y1 - y0
        den = ray[:, 0] * dy - ray[:, 1] * dx
        den = np.where(np.abs(den) < 1e-9, 1e-9, den)
        s = ((x0 - at[0]) * dy - (y0 - at[1]) * dx) / den
        u = ((x0 - at[0]) * ray[:, 1] - (y0 - at[1]) * ray[:, 0]) / den
        hit = (s > 0) & (u >= 0) & (u <= 1) & (at[2] + s * ray[:, 2] <= top) & (s < r)
        r = np.where(hit, s, r)
    ok = (r >= shortest) & (r < 60.0)
    return at, at + ray[ok] * r[ok, None]


def run(view, path, pose, walls=(), seconds=60.0, new_path=None):
    """Walks as the path follower does (turns in place above 0.25 rad, 20 deg/s, 0.3 m/s) on what the view allows. Returns the
    log of (t, action, pose) and whether every place was seen, from outside the body, before the robot came within 0.6 m."""
    t, log, x, y, yaw, side = 0.0, [], pose[0], pose[1], pose[2], 0.0
    view.set_path(t, path)
    while t < seconds:
        if new_path is not None:
            view.set_path(t, new_path((x, y, yaw), t))
        at, points = scan((x, y, yaw), walls)
        view.scan(t, at, points)
        act = view.decide(t, (x, y, yaw))
        log.append((t, act, (x, y, yaw)))
        if act[0] == 'blocked':
            break
        if act[0] == 'walk':
            follow, left, _ = core.follower_path(view.path, (x, y, yaw), act[1], 0.1)
            if math.hypot(path[-1][0] - x, path[-1][1] - y) < 0.35:
                break
            bearing = core.path_bearing(follow)
            if bearing is not None:
                yaw += float(np.clip(bearing, -0.035, 0.035))
                if abs(bearing) < 0.25 and act[1] > 0.2:
                    x, y = x + 0.03 * math.cos(yaw), y + 0.03 * math.sin(yaw)
        elif act[0] == 'turn':
            aim, side = core.look_aim(act[1], side)
            yaw += math.copysign(0.035, aim)
        if act[0] != 'turn':
            side = 0.0
        t += 0.1
    return log


def view(**values):
    return core.PathView(HEIGHT, AHEAD, **values)


def actions(log):
    out = []
    for _, act, _ in log:
        if not out or out[-1] != act[0]:
            out.append(act[0])
    return out


def walked(log):
    p = np.array([entry[2][:2] for entry in log])
    return float(np.hypot(*np.diff(p, axis=0).T).sum())


def test_a_path_straight_ahead_is_looked_at_first_and_then_walked_without_a_stop():
    log = run(view(), [(0, 0), (6, 0)], (0, 0, 0))
    assert actions(log) == ['wait', 'walk'] and walked(log) > 5.5
    assert next(t for t, act, _ in log if act[0] == 'walk') <= 0.31       # three scans


@pytest.mark.parametrize('bearing', [60, -90, 150, 180])
def test_the_robot_turns_and_looks_before_the_first_step(bearing):
    b = math.radians(bearing)
    log = run(view(), [(0, 0), (4 * math.cos(b), 4 * math.sin(b))], (0, 0, 0))
    first = next(k for k, (_, act, _) in enumerate(log) if act[0] == 'walk')
    assert log[0][1][0] == 'turn' and walked(log[:first + 1]) == 0.0
    off = abs(math.atan2(math.sin(log[first][2][2] - b), math.cos(log[first][2][2] - b)))
    assert off < math.radians(33) and walked(log) > 3.5                   # it had the path in view, and arrived
    assert log[first][0] <= abs(bearing) / 20.0 + 1.0


GALLERY = [((-3, 1.2), (3, 1.2)), ((3, 1.2), (3, 8)), ((-3, -1.2), (5.4, -1.2)), ((5.4, -1.2), (5.4, 8))]     # 2.4 m, to the left


@pytest.mark.parametrize('path, walls', [
    ([(0, 0), (-2, 0), (-2, -3), (1, -3)], []),                          # behind the robot, two sharp bends
    ([(0, 0), (4.2, 0), (4.2, 6)], GALLERY),                             # round the corner of a gallery
    ([(0, 0), (1.2, 0), (1.2, 4)], []),                                  # a bend close ahead
])
def test_every_place_was_seen_after_the_path_was_there_and_before_the_robot_came_near(path, walls):
    seen = {}

    class Watched(core.PathView):
        def scan(self, t, sensor, points, grid=None):
            core.PathView.scan(self, t, sensor, points, grid)
            for k in np.nonzero(self.scans[:, 0] >= self.min_scans)[0]:
                seen.setdefault(tuple(self.places[k, 0].round(3)), t)
    v = Watched(HEIGHT, AHEAD)
    log = run(v, path, (0, 0, 0), walls)
    assert walked(log) > core.path_length(core.polyline(path)) - 1.2     # it cuts the bends a little
    for k, (x, y) in enumerate(v.places[:, 0]):
        if v.arc[k] < 0.6:                                               # under the robot at the start
            continue
        near = next((t for t, _, p in log if math.hypot(p[0] - x, p[1] - y) < 0.55), None)
        assert near is None or seen.get((round(x, 3), round(y, 3)), 1e9) <= near


def test_new_paths_to_the_same_place_do_not_stop_the_robot():
    """ART plans every second; the paths differ a little."""
    def again(pose, t):
        return [pose[:2], (0.5 * (pose[0] + 8), 0.15 * math.sin(3 * round(t))), (8, 0)]
    log = run(view(), [(0, 0), (8, 0)], (0, 0, 0), new_path=again)
    assert actions(log) == ['wait', 'walk'] and walked(log) > 7.4


def test_a_new_path_to_the_side_is_looked_at_again():
    v = view()
    log = run(v, [(0, 0), (6, 0)], (0, 0, 0), seconds=5.0)
    x, y, yaw = log[-1][2]
    log = run(v, [(x, y), (x, y + 4)], (x, y, yaw))
    assert log[0][1][0] == 'turn' and walked(log) > 3.4


@pytest.mark.parametrize('wall', [0.8, 1.0, 1.7, 3.0])
def test_a_wall_the_map_does_not_have_ends_the_path_and_is_not_touched(wall):
    log = run(view(), [(0, 0), (4, 0)], (0, 0, 0), walls=[((wall, -3), (wall, 3))])
    kind, at, why = log[-1][1]
    assert kind == 'blocked' and why == 'hidden' and abs(at[0] - wall) < 0.15 and abs(at[1]) < 0.05
    assert wall - log[-1][2][0] > 0.70                                   # the body ends 0.45 m, the walking legs 0.58 m ahead


def test_a_wall_nearer_than_the_lidar_measures_is_not_free_space():
    """Run 17OF6Y, 495 s: no return at all."""
    log = run(view(), [(0, 0), (4, 0)], (0, 0, 0), walls=[((0.45, -3), (0.45, 3))])
    assert log[-1][1][0] == 'blocked' and walked(log) == 0.0


def test_what_was_seen_long_ago_does_not_count():
    v = view()
    v.set_path(0.0, [(0, 0), (4, 0)])
    for k in range(5):
        v.scan(0.1 * k, *scan((0, 0, 0)))
    assert v.decide(0.5, (0, 0, 0))[0] == 'walk'
    assert v.decide(9.0, (0, 0, 0))[0] == 'walk' and v.decide(11.0, (0, 0, 0))[0] == 'wait'


def test_a_robot_that_cannot_turn_gives_the_path_up():
    v = view()
    v.set_path(0.0, [(0, 0), (0, 4)])
    kinds = [v.decide(t, (0, 0, 0))[0] for t in np.arange(0.0, 30.0, 0.1)]
    assert kinds[0] == 'turn' and 'blocked' in kinds and 'walk' not in kinds


@pytest.mark.parametrize('bearing, side, aim', [
    (0.5, 0.0, 0.85), (-0.5, 0.0, -0.85), (3.0, 1.0, math.radians(175)), (-3.1, 1.0, math.radians(175)), (-3.1, 0.0, -math.radians(175)),
])
def test_the_turn_goes_past_the_place_and_keeps_its_side(bearing, side, aim):
    assert core.look_aim(bearing, side)[0] == pytest.approx(aim)


# ------------------------------------------------------------------------------- the robot's own body in the live check
def test_a_wall_close_in_front_is_not_the_robot():
    """Run 17OF6Y, 477 s: a wall 0.3 m in front of the LiDAR, 0.55 m ahead of the body centre."""
    grid = core.Grid(np.zeros((100, 100)), 0.2, 0.0, 0.0)
    wall = [((0.55, -2), (0.55, 2))]
    found = {}
    for name, own in (('before', {}), ('anymal_d', dict(own_half_length=0.45, own_half_width=0.30))):
        live = core.LiveObstacles(**own)
        live.add(0.0, scan((0, 0, 0), wall)[1], (0, 0, 0))
        places = live.update(0.0, grid)
        found[name] = core.way_blocked([(0, 0), (3, 0)], (0, 0, 0), places, 1.0, live.half_length, live.half_width)
    assert found['before'] is None and found['anymal_d'] is not None


def test_a_path_that_comes_back_past_the_robot_is_not_given_up():
    log = run(view(), [(0, 0), (1.5, 0), (1.5, 0.4), (-3, 0.4)], (0, 0, 0))
    assert not [act for _, act, _ in log if act[0] == 'blocked'] and log[-1][2][0] < -2.5


def test_new_paths_do_not_move_the_limit_of_what_was_seen():
    v, wall = view(), [((3.0, -3.0), (3.0, 3.0))]
    v.set_path(0.0, [(0, 0), (6, 0)])
    for k in range(4):
        v.scan(0.1 * k, *scan((0, 0, 0), wall))
    first = v.seen(0.5, (0, 0, 0))[0]
    for k in range(10):                                                   # the same path again, and others beside it, no scan
        v.set_path(0.5, [(0, 0), (6, 0.1 * (k % 2))])
    assert first <= 3.21 and v.seen(0.5, (0, 0, 0))[0] <= first + 0.25


def test_a_place_that_something_moved_onto_is_not_seen_any_longer():
    v = view()
    v.set_path(0.0, [(0, 0), (6, 0)])
    for k in range(10):
        v.scan(0.1 * k, *scan((0, 0, 0)))
    assert v.decide(1.0, (0, 0, 0))[1] > 3.5
    thing = [((2.0, -0.6), (2.0, 0.6))]
    v.scan(1.0, *scan((0, 0, 0), thing))
    assert v.decide(1.0, (0, 0, 0))[1] > 3.5                              # one scan is not enough
    for k in range(3):
        v.scan(1.1 + 0.1 * k, *scan((0, 0, 0), thing))
    assert v.decide(1.4, (0, 0, 0))[1] < 2.1


@pytest.mark.parametrize('nose_up', [0, 8, 12, 14])
def test_a_rise_is_not_taken_for_a_blind_place(nose_up):
    """The body on a plane that rises by nose_up: the scan of level ground, turned with the body, and lines that know its pitch."""
    v, up = view(), math.radians(nose_up)
    v.set_path(0.0, [(0, 0), (6, 0)])
    turn = np.array([[math.cos(up), 0, -math.sin(up)], [0, 1, 0], [math.sin(up), 0, math.cos(up)]])
    grid = core.Grid(np.fromfunction(lambda i, j: math.tan(up) * (0.2 * (i + 0.5) - 10.0), (100, 100)), 0.2, 0.0, 0.0)
    for k in range(5):
        at, points = scan((0, 0, 0))
        v.scan(0.1 * k, turn @ at, points @ turn.T, grid, -up)
    assert v.decide(0.5, (0, 0, 0))[0] == 'walk'


def test_the_time_of_a_look_does_not_run_while_the_robot_is_held():
    v = view()
    v.set_path(0.0, [(0, 0), (-4, 0)])
    assert v.decide(0.0, (0, 0, 0))[0] == 'turn'
    v.pause()                                                             # held for 40 s
    assert v.decide(40.0, (0, 0, 0))[0] == 'turn' and v.decide(64.0, (0, 0, 0))[0] == 'turn'
    assert v.decide(65.1, (0, 0, 0))[::2] == ('blocked', 'no_turn')


@pytest.mark.parametrize('goal_side', [False, True])
def test_paths_that_can_never_be_looked_at_make_the_goal_unreachable(goal_side):
    def trial(robot_of):
        config = core.Config()
        config.goal_side_timer = goal_side
        nav, grid, states = core.Navigator(config), core.Grid(np.zeros((100, 100)), 0.2, 0.0, 0.0), []
        for k in range(600):
            t, robot = 0.1 * k, robot_of(k)
            nav.set_goal(t, (8.0, 0.0))
            request = nav.request(t, robot, grid)
            if request is not None:
                nav.result(t, request, True, [robot, (3.0 + robot[0], 0.0)])
            if k % 40 == 39 and nav.plan is not None:                     # after 4 s of looking
                nav.not_seen(t, robot)
            nav.update(t)
            states.append(nav.status(t, robot)['state'])
        return states
    assert 'UNREACHABLE' in trial(lambda k: (0.0, 0.0))
    assert 'UNREACHABLE' not in trial(lambda k: (0.02 * k, 0.0))          # it gets on, 0.8 m between two of them


def test_what_stopped_the_robot_is_remembered_while_it_looks_elsewhere():
    grid = core.Grid(np.zeros((100, 100)), 0.2, 0.0, 0.0)
    a, b = np.meshgrid(np.arange(-0.4, 0.4, 0.05), np.arange(-0.4, 0.4, 0.05))
    thing = np.stack([1.5 + a.ravel(), b.ravel(), np.full(a.size, 0.7)], axis=1)
    ground, away = thing * (1, 1, 0), (0.0, 0.0, math.pi)
    for keep, left in ((False, 0), (True, 1)):
        live = core.LiveObstacles()
        live.add(0.0, thing, (0, 0, 0))                                   # one glimpse, in passing
        assert len(live.update(0.0, grid))
        if keep:
            live.keep((1.2, 0.0), 1.5, 20.0)
        live.add(12.0, thing[:0], away)
        assert bool(len(live.update(12.0, grid))) == bool(left)
    live.add(13.0, ground, (0, 0, 0))                                     # it has gone
    assert len(live.update(13.0, grid)) == 0
    live.add(14.0, thing, (0, 0, 0))
    live.update(14.0, grid)
    live.add(17.0, thing[:0], away)
    assert len(live.update(17.0, grid)) == 0                              # and nothing is kept of the one before


# ------------------------------------------------------------------------------------------------------- the adapter
rospy = pytest.importorskip('rospy')
nav_msgs = pytest.importorskip('nav_msgs.msg')
import art_nav_adapter as adapter  # noqa: E402


class _Pub:
    def __init__(self):
        self.sent = []

    def publish(self, msg):
        self.sent.append([(p.pose.position.x, p.pose.position.y) for p in msg.poses])


def _adapter(v):
    rospy.rostime.set_rostime_initialized(True)
    a = adapter.Adapter.__new__(adapter.Adapter)
    a.lock, a.view, a.path_pub, a.events = threading.RLock(), v, _Pub(), []
    a.path_cut, a.path_step, a.look_length = 4.0, 0.1, 0.3
    a.event = lambda name, **fields: a.events.append((name, fields))
    return a


def test_the_adapter_hands_out_only_what_was_seen_and_turns_for_the_rest():
    a = _adapter(view())
    stamp = rospy.Time(5.0)
    a.hand_over([(0, 0), (1, 0)], dict(points=[(0, 0), (0, 4)], planned=stamp, goal_id=1), stamp, 5.0)
    assert a.path_pub.sent == []                                          # nothing to walk on yet
    pose = (0.0, 0.0, HEIGHT, 0.0, 0.0, 0.0)
    a.follow_seen(a.view.decide(5.0, (0, 0, 0)), pose, rospy.Time(5.0))
    (x0, y0), (x1, y1) = a.path_pub.sent[-1]
    assert (x0, y0) == (0, 0) and math.hypot(x1, y1) == pytest.approx(0.3) and math.atan2(y1, x1) > math.radians(90)
    a.follow_seen(('turn', 1.5), pose, rospy.Time(5.1))
    assert len(a.path_pub.sent) == 1                                      # not at every step
    for k in range(4):
        a.view.scan(5.2 + 0.1 * k, *scan((0, 0, math.pi / 2)))
    turned = (0.0, 0.0, HEIGHT, 0.0, 0.0, math.pi / 2)
    act = a.view.decide(5.6, (0, 0, math.pi / 2))
    a.follow_seen(act, turned, rospy.Time(5.6))
    assert act[0] == 'walk' and len(a.path_pub.sent[-1]) > 30
    a.follow_seen(('wait', None), turned, rospy.Time(5.7))
    assert a.path_pub.sent[-1] == [(0.0, 0.0)]
    rospy.rostime.set_rostime_initialized(False)


def test_switched_off_the_path_goes_out_as_before():
    a = _adapter(None)
    stamp = rospy.Time(5.0)
    a.hand_over([(0, 0), (1, 0)], dict(points=[(0, 0), (0, 4)], planned=stamp, goal_id=1), stamp, 5.0)
    assert a.path_pub.sent == [[(0, 0), (1, 0)]] and adapter.Adapter.view is None
    rospy.rostime.set_rostime_initialized(False)


def test_a_look_is_finished_before_another_path_is_taken():
    a = _adapter(view())
    had = a.following = dict(points=[(0, 0), (0, 3)], goal_id=1)
    assert not a.keeps_look(had, 1, 10.0)                                 # it does not look
    a.looking = (10.0, 0.0)
    assert a.keeps_look(had, 1, 12.0) and a.keeps_look(had, 1, 35.0)
    assert not a.keeps_look(had, 1, 35.1)                                 # not for ever
    assert not a.keeps_look(had, 2, 12.0)                                 # another goal
    assert not a.keeps_look(dict(points=[], goal_id=1), 1, 12.0)          # not the path the follower has
    a.view = None
    assert not a.keeps_look(had, 1, 12.0)
