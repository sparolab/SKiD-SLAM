"""SKID_ART_TURN_ROOM in art_nav_adapter.py (core.TurnRoom): room for the walking legs before and during a turn in place. A small
map with walls stands for the height map; a robot that turns and walks as the path follower does stands for the drive. No ROS master.

    python3 -m pytest -p no:cacheprovider ros1/skid_exploration/test/art/test_art_turn_room.py
"""
import math
import sys

import numpy as np

sys.dont_write_bytecode = True
from skid_exploration import art_nav_core as core

RES, FRONT, BACK, HALF = 0.2, 0.543, 0.576, 0.336          # the ANYmal D's walking legs


def world(walls=(), slope=0.0, unseen=None, noise=0.0, size=12.0):
    """The measured map round (0, 0): ground that rises by slope along x, walls ((x0, y0), (x1, y1)) 1.2 m high, unseen(x, y) not measured."""
    n = int(size / RES)
    grid = core.Grid(np.zeros((n, n), np.float32), RES, 0.0, 0.0)
    x, y = grid.centres()
    z = slope * x + 0.0 * y + np.random.default_rng(3).normal(0.0, noise, (n, n)) * (noise > 0.0)
    for (x0, y0), (x1, y1) in walls:
        for u in np.linspace(0.0, 1.0, 400):
            ij = grid.index(x0 + u * (x1 - x0), y0 + u * (y1 - y0))
            if ij is not None:
                z[ij] = slope * x[ij[0], 0] + 1.2
    if unseen is not None:
        z = np.where(unseen(x, y), np.nan, z)
    grid.z = np.asarray(z, np.float32)
    return grid


def room():
    return core.TurnRoom(FRONT, BACK, HALF, RES)


def deepest(grid, pose, start=None):
    """The deepest a cell that stands out lies in the box at the pose."""
    r = room()
    cells, _ = r.around(grid, pose)
    return float(r.depth(cells, pose).max()) if len(cells) else 0.0


def loop(grid, pose, goal, seconds=60.0, r=None):
    """Turns in place to the bearing `goal` (rad, map) at 20 deg/s, as the follower does with what the check allows."""
    r, (x, y, yaw), log = r or room(), pose, []
    for k in range(int(seconds * 10)):
        turn = math.atan2(math.sin(goal - yaw), math.cos(goal - yaw))
        if abs(turn) < 0.1:
            break
        what, side, _ = r.decide((x, y, yaw), turn, grid)
        log.append((what, side, (x, y, yaw)))
        if what in ('turn', 'round'):
            yaw += math.copysign(0.035, core.side_aim(turn, side))
        elif what == 'ahead':
            x, y = x + 0.03 * math.cos(yaw), y + 0.03 * math.sin(yaw)
        else:
            break
    return log, (x, y, yaw)


def test_open_ground_and_slopes_never_refuse_a_turn():
    rng = np.random.default_rng(0)
    for slope in (0.0, 0.2, 0.4):
        grid = world(slope=slope, noise=0.03)
        for _ in range(60):
            pose, turn = (*rng.uniform(-3, 3, 2), rng.uniform(-3, 3)), rng.uniform(-3.1, 3.1)
            assert room().decide(pose, turn, grid)[0] == 'turn'


def test_a_wall_out_of_the_legs_reach_does_not_matter():
    grid = world(walls=[((-3, 0.9), (3, 0.9))])
    for turn in (-3.0, -1.0, 1.0, 3.0):
        assert room().decide((0.0, 0.0, 0.0), turn, grid)[0] == 'turn'


def test_a_fence_along_the_side_refuses_both_ways_and_the_robot_walks_on_first():
    """Along a fence that ends 0.5 m ahead: no room to turn round beside it, room behind its end."""
    grid = world(walls=[((-4, 0.5), (0.5, 0.5))])
    log, end = loop(grid, (0.0, 0.05, 0.0), math.pi)
    assert log[0][0] == 'ahead' and end[0] > 0.3 and abs(math.sin(end[2])) < 0.15 and math.cos(end[2]) < 0.0
    for _, _, pose in log:
        assert deepest(grid, pose) <= 0.25 * RES + 0.03


def test_the_other_way_round_is_taken_when_only_that_is_free():
    """Posts at the rear right: to face left behind the robot the short way (left) moves the hind legs into them, the long way does not."""
    grid = world(walls=[((-0.3, -0.5), (0.1, -0.5))])
    what, side, _ = room().decide((0.0, -0.05, 0.0), math.radians(95), grid)
    assert (what, side) != ('turn', 1.0)
    grid = world(walls=[((0.1, 0.5), (0.3, 0.5))])            # posts at the front left, asked for 170 deg to the left
    what, side, _ = room().decide((0.0, 0.05, 0.0), math.radians(170), grid)
    assert what != 'turn'
    free = [(t, room().decide((0.0, 0.05, 0.0), t, grid)[:2]) for t in np.radians([-130, -100, -60, -30])]
    assert all(got == ('turn', -1.0) for t, got in free if t > math.radians(-90)), free


def test_a_robot_that_touches_the_fence_already_may_turn_away_from_it():
    """The start of run 2FtYAq: the fence inside the box at the front left corner."""
    grid = world(walls=[((0.3, 0.3), (3.0, 0.3))])
    assert deepest(grid, (0.0, 0.0, 0.0)) > 0.0
    what, side, log = room().decide((0.0, 0.0, 0.0), math.radians(-60), grid)
    assert (what, side) == ('turn', -1.0) and log['touching'] > 0
    assert room().decide((0.0, 0.0, 0.0), math.radians(60), grid)[:2] != ('turn', 1.0)


def test_many_small_steps_do_not_creep_into_a_wall():
    grid = world(walls=[((-4, 0.5), (4, 0.5))])
    r, yaw = room(), 0.0
    for _ in range(200):                                       # asked for 6 deg to the left again and again, in one place
        what, side, _ = r.decide((0.0, 0.0, yaw), 0.1, grid)
        if (what, side) != ('turn', 1.0):
            break
        yaw += 0.035
    assert deepest(grid, (0.0, 0.0, yaw)) <= RES


def test_ten_turns_one_after_another_do_not_drift_into_a_wall():
    grid = world(walls=[((-4, 0.5), (4, 0.5))])
    for step in (0.04, 0.1, 0.3, 1.0):
        r, yaw = room(), 0.0
        for _ in range(10):                                    # each is a turn of its own: asked for, made, ended
            what, side, _ = r.decide((0.0, 0.05, yaw), step, grid)
            if (what, side) == ('turn', 1.0):
                yaw += step
            r.end()
        assert deepest(grid, (0.0, 0.05, yaw)) <= 0.25 * RES + 1e-6
    r = room()                                     # moved on by 0.2 m: a place of its own
    r.decide((0.0, 0.05, 0.0), 0.1, grid)
    r.decide((0.25, 0.05, 0.0), 0.1, grid)
    assert r.start[0] == 0.25


def test_a_narrow_gallery_says_no_room_instead_of_trying_for_ever():
    grid = world(walls=[((-5, 0.5), (5, 0.5)), ((-5, -0.5), (5, -0.5))])
    log, _ = loop(grid, (0.0, 0.0, 0.0), math.pi, seconds=120.0)
    assert log[-1][0] == 'none' and len(log) < 120 and sum(1 for w in log if w[0] == 'ahead') > 0
    grid = world(walls=[((-5, 0.9), (5, 0.9)), ((-5, -0.9), (5, -0.9))])     # 1.8 m wide: it may turn round
    _, end = loop(grid, (0.0, 0.0, 0.0), math.pi)
    assert math.cos(end[2]) < -0.9


def test_no_piece_ahead_into_a_wall_or_over_ground_nobody_measured():
    beside = [((-4, 0.5), (4, 0.5)), ((-4, -0.5), (4, -0.5))]
    assert room().decide((0.0, 0.0, 0.0), 3.0, world(walls=beside))[0] == 'ahead'
    assert room().decide((0.0, 0.0, 0.0), 3.0, world(walls=beside + [((0.7, -0.4), (0.7, 0.4))]))[0] == 'none'
    assert room().decide((0.0, 0.0, 0.0), 3.0, world(walls=beside, unseen=lambda x, y: x > 0.6))[0] == 'none'


def test_a_drop_beside_the_robot_counts_like_a_wall():
    grid = world()
    x, y = grid.centres()
    grid.z = np.where(np.broadcast_to(y, grid.z.shape) > 0.45, -0.6, grid.z).astype(np.float32)
    assert room().decide((0.0, 0.05, 0.0), 1.5, grid)[0] != 'turn'


def test_ground_nobody_measured_is_named_but_does_not_refuse_a_turn():
    what, _, log = room().decide((0.0, 0.0, 0.0), 1.5, world(unseen=lambda x, y: x < -0.3))
    assert what == 'turn' and log['unseen'] > 0
    assert room().decide((0.0, 0.0, 0.0), 1.5, None)[0] == 'turn'
    assert room().decide((0.0, 0.0, 0.0), 1.5, world(unseen=lambda x, y: x < 99))[0] == 'turn'


def test_what_only_the_live_scans_show_counts_too():
    live = [(0.1, 0.5), (0.3, 0.5), (-0.1, 0.5)]
    assert room().decide((0.0, 0.0, 0.0), 1.5, world())[0] == 'turn'
    assert room().decide((0.0, 0.05, 0.0), 1.5, world(), live)[:2] != ('turn', 1.0)


def test_the_direction_for_the_follower_keeps_to_its_side():
    assert 0.0 < core.side_aim(0.5, 1.0) < math.pi and -math.pi < core.side_aim(0.5, -1.0) < 0.0
    assert core.side_aim(0.5, 1.0) == 0.85 and core.side_aim(-3.0, 1.0) == math.radians(175.0)


# ------------------------------------------------------------------------------- the adapter
import threading  # noqa: E402

import pytest  # noqa: E402

rospy = pytest.importorskip('rospy')
pytest.importorskip('grid_map_msgs')
import art_nav_adapter as adapter  # noqa: E402


class _Pub:
    def __init__(self):
        self.sent = []

    def publish(self, msg):
        self.sent.append([(p.pose.position.x, p.pose.position.y) for p in msg.poses] if hasattr(msg, 'poses') else msg)


def drive(monkeypatch, grid, pose, goal, path, option=True, seconds=20.0, looked=False):
    """The adapter's own step() at 10 Hz with a stand-in for ART (the same path every second) and for the follower (turns in
    place above 0.25 rad, else walks 0.3 m/s). looked: the LiDAR has seen the whole path, so only the follower turns."""
    clock = [100.0]
    monkeypatch.setattr(adapter.rospy.Time, 'now', staticmethod(lambda: rospy.Time.from_sec(clock[0])))
    monkeypatch.setattr(adapter.rospy, 'get_time', lambda: clock[0])
    rospy.rostime.set_rostime_initialized(True)
    a = adapter.Adapter.__new__(adapter.Adapter)
    a.lock, a.wake, a.events, a.robot, a.map_frame = threading.RLock(), threading.Event(), [], 'robot2', 'robot2/map'
    a.event = lambda name, **fields: a.events.append((round(clock[0], 1), name, fields))
    a.path_pub, a.status_pub, a.nav, a.log = _Pub(), _Pub(), core.Navigator(), None
    a.path_cut, a.path_step, a.look_length, a.look_at_goal, a.live_close, a.live_ahead = 4.0, 0.1, 0.3, True, 0.4, 1.0
    a.look_block_s, a.live_block_s, a.stuck_cmd, a.restart_s, a.command = 20.0, 2.0, 0.1, 0.0, None
    a.grid = a.seen = a.measured = grid
    a.map_watch = a.pending = a.last_state = a.last_status = a.last_stop_path = a.last_look = a.following = a.turned = None
    a.nav_fix, a.reset_pub, a.block_pub, a.planner_failures, a.planner_restarts = False, None, None, 0, 0
    a.view = core.PathView(1.04, 0.25)
    if looked:
        a.view.seen = lambda t, robot: (core.path_length(core.trim_to_robot(a.view.path, robot)[0]), None)
    if option:
        a.room = room()
    x, y, yaw = pose
    track = []
    for k in range(int(seconds * 10)):
        t = clock[0] = 100.0 + 0.1 * k
        a.pose, a.pose_stamp, a.grid_stamp = (x, y, 1.04, 0.0, 0.0, yaw), rospy.Time.from_sec(t), t
        a.nav.set_goal(t, (goal[0], goal[1], 0.0), (x, y))
        if k % 10 == 0:                                           # ART answers, always with the same path
            a.pending, a.nav.inflight, a.nav.next_plan = None, None, 0.0
            request = a.nav.request(t, (x, y), grid, grid)
            if request is not None:
                a.nav.result(t, request, path is not None, points=path)
                if a.nav.plan is not None:
                    a.hand_over(None, dict(points=path, planned=rospy.Time.from_sec(t), goal_id=a.nav.goal_id), rospy.Time.from_sec(t), t)
        a.nav.next_plan = t + 99.0
        a.step()
        a.pending = None
        sent = a.path_pub.sent[-1] if a.path_pub.sent else [(0.0, 0.0)]
        bearing = core.path_bearing(sent) if len(sent) > 1 else None
        if bearing is not None:
            yaw += float(np.clip(bearing, -0.035, 0.035)) if abs(bearing) > 0.25 else 0.0
            if abs(bearing) <= 0.25 and math.hypot(*sent[-1]) > 0.3:
                x, y = x + 0.03 * math.cos(yaw), y + 0.03 * math.sin(yaw)
                if sent[-1][1] == 0.0 and len(sent) == 2:        # the straight piece ahead is used up while it is walked
                    a.path_pub.sent[-1] = [(0.0, 0.0), (max(0.0, sent[-1][0] - 0.03), 0.0)]
        track.append((x, y, yaw))
    rospy.rostime.set_rostime_initialized(False)
    return a, track


GALLERY = [((-5, 0.5), (5, 0.5)), ((-5, -0.5), (5, -0.5))]


@pytest.mark.parametrize('looked, path', [(False, [(0, 0), (-4, 0)]), (True, [(0, 0), (-4, 0)]), (False, None)])
def test_the_adapter_checks_all_three_turns(monkeypatch, looked, path):
    """To look along a path, by the follower for a path that begins behind, and towards a goal without a path."""
    grid = world(walls=GALLERY)
    a, track = drive(monkeypatch, grid, (0.0, 0.0, 0.0), (-4.0, 0.0), path, looked=looked, seconds=40.0)
    why = {'look': (False, True), 'follower': (True, True), 'goal': (False, False)}
    said = [f for _, name, f in a.events if name == 'turn_room']
    assert said and why[said[0]['why']] == (looked, path is not None)
    assert max(deepest(grid, p) for p in track) <= 0.05 + 0.03 and said[-1]['what'] == 'none'
    assert a.nav.state(100.0 + 39.9, track[-1][:2])[0] == 'UNREACHABLE'
    b, track = drive(monkeypatch, grid, (0.0, 0.0, 0.0), (-4.0, 0.0), path, option=False, looked=looked, seconds=20.0)
    assert max(deepest(grid, p) for p in track) > 0.05 + 0.02         # without the option it turns into the wall
    assert not [1 for _, name, _ in b.events if name == 'turn_room']


def test_the_goal_becomes_unreachable_after_the_usual_time(monkeypatch):
    grid = world(walls=GALLERY + [((0.9, -0.5), (0.9, 0.5))])         # no piece ahead either
    a, track = drive(monkeypatch, grid, (0.0, 0.0, 0.0), (-4.0, 0.0), [(0, 0), (-4, 0)], seconds=15.0)
    at = [t for t, name, f in a.events if name == 'state' and f['state'] == 'UNREACHABLE']
    assert at and 107.5 <= at[0] <= 110.5 and max(abs(p[2]) for p in track) == 0.0


@pytest.mark.parametrize('looked', [False, True])
def test_in_open_ground_the_robot_does_the_same_with_and_without_the_option(monkeypatch, looked):
    tracks = [drive(monkeypatch, world(), (0.0, 0.0, 0.0), (-4.0, 0.5), [(0, 0), (-4, 0.5)], option=o, looked=looked)[1] for o in (False, True)]
    assert np.allclose(tracks[0], tracks[1], atol=0.25)
