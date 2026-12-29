"""SKID_ART_KEEP_WAY in art_nav_adapter.py: a robot that ART guides does not leave its way without a reason (core.KeepWay). First the
rule alone, then what the Navigator makes of an answer that is not taken, then the adapter's own on_goal, convert, step and plan
with an ART that answers with given ways. The adapter tests need rospy, nav_msgs and grid_map_msgs to import it; no ROS master.

    python3 -m pytest -p no:cacheprovider envs/common/ros1/skid_exploration/test/test_art_keep_way.py
"""
import math
import os
import sys
import threading

import numpy as np
import pytest
import yaml

sys.dont_write_bytecode = True
TEST = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, os.path.join(TEST, '..', 'scripts'))
import art_nav_core as core  # noqa: E402

CONFIG = os.path.join(TEST, '..', '..', 'skid_hardware', 'config', 'art')
CLOSE = 0.4                                     # live_close_m of the adapter
GO2 = core.Follower(lookAheadDis=0.5, dirDiffThre=0.25, maxYawRate=20.0, yawRateGain=1.0, stopYawRateGain=7.5, maxAccel=0.3,
                    maxSpeed=0.5, autonomySpeed=0.5)
HERE, GOAL = (0.0, 0.0, 0.0), (5.0, 0.0, 0.0)
STRAIGHT = [(0.0, 0.0), (5.0, 0.0)]
ROUND = [(0.0, 0.0), (2.5, 1.6), (5.0, 0.0)]    # 0.9 m longer than STRAIGHT


def flat(z=0.0):
    return core.Grid(np.full((100, 100), z, np.float32), 0.2, 0.0, 0.0)


def ground(x0, x1, y0, y1, z, base=0.0):
    """Flat ground with height z over a rectangle."""
    g = flat(base)
    xs, ys = np.broadcast_arrays(*g.centres())
    g.z[(xs >= x0) & (xs <= x1) & (ys >= y0) & (ys <= y1)] = z
    return g


def marks(*at):
    """LiveObstacles of the Go2 that shows something at these places."""
    live = core.LiveObstacles(half_length=0.55, half_width=0.35, own_half_length=0.36, own_half_width=0.17)
    live.cells = {k: [0.0, 0.0, x, y, True, 0.0] for k, (x, y) in enumerate(at)}
    return live


def thing(x, y):
    return marks((x, y - 0.1), (x, y + 0.1), (x + 0.2, y - 0.1), (x + 0.2, y + 0.1))


def plan(points, stamp=0.0, goal=GOAL, given=None, measured=None):
    out = core.Plan(core.polyline(points), stamp, 1, goal, points[-1], 0.0, False)
    out.given, out.measured = given or flat(), measured or given or flat()
    return out


def rule(margin=0.49):
    return core.KeepWay(GO2, margin)


def choose(way, new, live=None, t=3.0, pose=HERE, speed=0.5, goal=GOAL, now=None, margin=0.49):
    live, now = live or marks(), now or flat()
    passable, _ = core.slope_traversability(now, 0.0, blocks=[(x, y, CLOSE) for x, y in live.places().tolist()])
    out = rule(margin).choose(t, pose, speed, goal, way, new, live, now, passable)
    return out['decision'], out['why'], out


# ------------------------------------------------------------------------------------------- the margin
@pytest.mark.parametrize('platform, margin', [('hercules_go2', 0.49), ('anymal_c', 0.60)])
def test_the_margin_comes_from_the_robot_s_own_feet(platform, margin):
    with open(os.path.join(CONFIG, platform, 'art_planner.yaml')) as f:
        feet = yaml.safe_load(f)['robot']['feet']
    assert core.planner_margin(feet['offset']['y'], feet['reach']['y'], CLOSE) == pytest.approx(margin)


@pytest.mark.parametrize('side, go2, anymal', [(0.45, 'blocked', 'blocked'), (0.55, 'good', 'blocked'), (0.65, 'good', 'good')])
def test_something_beside_the_way_is_judged_with_that_margin(side, go2, anymal):
    """3 m ahead, on nobody's next metre; the body's own box (0.35 m) would leave all three beside the way."""
    live = marks((3.0, side), (3.2, side))
    assert core.way_blocked(STRAIGHT, HERE, live.places(), float('inf'), live.half_length, live.half_width) is None
    for margin, why in ((0.49, go2), (0.60, anymal)):
        assert choose(plan(STRAIGHT), plan(ROUND), live, margin=margin)[1] == why


# ------------------------------------------------------------------------------------------- when the robot stays
def test_a_good_way_is_kept_and_the_later_arrival_is_logged():
    decision, why, out = choose(plan(STRAIGHT), plan(ROUND))
    assert (decision, why) == ('keep', 'good') and out['arrive_s'][0] < out['arrive_s'][1]
    assert out['age_s'] == 3.0 and out['rest_m'] == 5.0 and 1.0 < out['deviation_m'] < 1.1            # ROUND, 2 m from its start


def test_a_way_on_which_it_arrives_sooner_is_taken():
    assert choose(plan(ROUND), plan(STRAIGHT))[:2] == ('new', 'sooner')


def test_the_turn_counts():
    """The new way is 1 m shorter, but it begins behind the robot."""
    ahead, behind = [(0.0, 0.0), (3.0, 0.0), (3.0, 3.0), (-2.0, 3.0)], [(0.0, 0.0), (-4.0, 0.0), (-4.0, 3.0), (-2.0, 3.0)]
    goal = (-2.0, 3.0, 0.0)
    decision, why, out = choose(plan(ahead, goal=goal), plan(behind, goal=goal), goal=goal)
    assert core.path_length(core.polyline(ahead)) - core.path_length(core.polyline(behind)) == pytest.approx(2.0)
    assert (decision, why) == ('keep', 'good')
    assert choose(plan(ahead, goal=goal), plan(behind, goal=goal), goal=goal, pose=(0.0, 0.0, math.pi))[1] == 'sooner'


def test_the_time_of_a_way_is_that_of_the_path_follower():
    assert GO2.arrival_s([(0.0, 0.0), (5.0, 0.0)], HERE, 0.5) == pytest.approx(10.0, abs=0.2)
    assert GO2.arrival_s([(0.0, 0.0), (5.0, 0.0)], HERE, 0.0) == pytest.approx(10.8, abs=0.3)          # 0.3 m/s2 up to 0.5 m/s
    turn = (math.pi - 0.25) / math.radians(20.0)                                                        # to within dirDiffThre
    assert GO2.arrival_s([(0.0, 0.0), (-5.0, 0.0)], (0.0, 0.0, 0.01), 0.0) == pytest.approx(10.8 + turn, abs=1.0)
    assert core.Follower(maxSpeed=0.5, autonomySpeed=0.3).speed == 0.3
    assert GO2.arrival_s([(0.0, 0.0)], HERE) == 0.0


def test_an_answer_without_length_is_nothing_to_take():
    assert choose(plan(STRAIGHT), plan([(-1.0, 0.0), (0.0, 0.0)]))[:2] == ('keep', 'new_empty')


# ------------------------------------------------------------------------------------------- when it changes
def test_something_in_the_way_far_ahead():
    decision, why, out = choose(plan(STRAIGHT), plan(ROUND), thing(3.5, 0.0))
    assert (decision, why) == ('new', 'blocked') and abs(out['at'][0] - 3.6) < 0.2


@pytest.mark.parametrize('x, why', [(5.58, 'blocked'), (5.65, 'good')])
def test_something_beyond_the_end_of_the_way(x, why):
    """0.6 m ahead of the body's middle at the end of it; the new way, which ends there too, needs 0.55 m, the body's own box."""
    assert choose(plan(STRAIGHT), plan(ROUND), marks((x, -0.1), (x, 0.1)))[:2] == ({'good': 'keep', 'blocked': 'new'}[why], why)


def test_what_lies_behind_the_robot_on_its_way_does_not_count():
    assert choose(plan(STRAIGHT), plan(ROUND), thing(1.0, 0.0), pose=(2.5, 0.0, 0.0))[1] == 'good'


@pytest.mark.parametrize('goal, why', [((5.0, 0.9, 0.0), 'good'), ((5.0, 1.1, 0.0), 'other_goal'), ((-5.0, 0.0, 0.0), 'other_goal')])
def test_another_goal(goal, why):
    """A goal that creeps on (GBPlanner's look-ahead point, half a metre at a time) is the same one; a goal that jumps is not."""
    assert choose(plan(STRAIGHT), plan(ROUND), goal=goal)[1] == why


def test_a_way_becomes_old_and_ends():
    assert choose(plan(STRAIGHT), plan(ROUND), t=9.9)[1] == 'good'
    assert choose(plan(STRAIGHT), plan(ROUND), t=10.1)[:2] == ('new', 'old')
    assert choose(plan(STRAIGHT), plan([(3.6, 0.0), (4.2, 0.6), (5.0, 0.0)]), pose=(3.6, 0.0, 0.0))[1] == 'good'
    assert choose(plan(STRAIGHT), plan([(3.7, 0.0), (4.2, 0.6), (5.0, 0.0)]), pose=(3.7, 0.0, 0.0))[:2] == ('new', 'ends')


@pytest.mark.parametrize('margin, off, why', [(0.49, 0.45, 'good'), (0.49, 0.55, 'off_way'), (0.60, 0.55, 'good'), (0.60, 0.65, 'off_way')])
def test_a_robot_that_was_moved_off_its_way_takes_the_new_one(margin, off, why):
    """It slipped or was pushed to the side. It walks back to its way from within the strip that ART kept free, not from farther off."""
    here = (1.0, -off, 0.0)
    way, new = plan(STRAIGHT), plan([here[:2], (-2.8, -off), (-2.8, 0.0), (5.0, 0.0)])       # round something: a much later arrival
    decision, reason, out = choose(way, new, pose=here, margin=margin)
    assert (decision, reason, out['off_way_m']) == ({'good': 'keep', 'off_way': 'new'}[why], why, off)
    if why == 'off_way':                        # also a way with something farther ahead, for which no other way would be left
        assert choose(way, new, marks((-1.4, -off), (-1.6, -off)), pose=here, margin=margin)[:2] == ('new', 'off_way')


# ------------------------------------------------------------------------------------------- the ground under it
def test_ground_learnt_late_ends_the_way():
    """A bar 0.6 m high that the map did not have when the way was planned; the scans' marks leave it to the map."""
    decision, why, out = choose(plan(STRAIGHT), plan(ROUND), now=ground(3.0, 3.4, -0.8, 0.8, 0.6))
    assert (decision, why) == ('new', 'ground_changed') and 2.9 < out['at'][0] < 3.5


@pytest.mark.parametrize('y0, y1, z, why', [
    (-0.3, 0.3, 0.08, 'good'), (-0.3, 0.3, 0.12, 'ground_changed'), (-0.3, 0.3, -0.12, 'ground_changed'),       # ART allows a foot 0.10 m
    (0.4, 1.0, 0.6, 'good'), (0.2, 1.0, 0.6, 'ground_changed'),                                                 # within 0.35 m of the way
])
def test_how_much_and_where_the_ground_may_change(y0, y1, z, why):
    assert choose(plan(STRAIGHT), plan(ROUND), now=ground(3.0, 3.4, y0, y1, z))[1] == why


def test_lost_ground_ends_the_way():
    assert choose(plan(STRAIGHT), plan(ROUND), now=ground(3.0, 3.4, -0.3, 0.3, np.nan))[:2] == ('new', 'ground_lost')


def test_assumed_ground_says_nothing_until_it_is_measured():
    """The Go2 sees no flat ground within 3.8 m: ART is given the plane the robot stands on there, 0.10 m off already at 1.5 deg of sway."""
    measured = ground(1.0, 3.0, -0.6, 0.6, np.nan)
    way, new = plan(STRAIGHT, given=ground(1.0, 3.0, -0.6, 0.6, 0.15), measured=measured), plan(ROUND)
    assert choose(way, new, now=measured)[1] == 'good'                                      # assumed then, not measured now
    assert choose(way, new, now=ground(1.0, 3.0, -0.6, 0.6, 0.12))[1] == 'good'
    assert choose(way, new, now=ground(1.0, 3.0, -0.6, 0.6, 0.75))[1] == 'ground_changed'   # an object stands there


def test_ground_that_art_did_not_know_is_not_compared():
    """ART keeps its feet off unknown ground, so what is measured there later lies beside them (KNOWN_ISSUES)."""
    then, now = ground(3.0, 3.4, -0.3, 0.3, np.nan), ground(3.0, 3.4, -0.3, 0.3, 0.6)
    assert choose(plan(STRAIGHT, given=then), plan(ROUND), now=now)[1] == 'good'
    assert choose(plan(STRAIGHT, given=flat(), measured=then), plan(ROUND), now=now)[1] == 'ground_changed'     # assumed: it is


def test_the_map_window_moves_with_the_robot():
    moved = core.Grid(np.zeros((100, 100), np.float32), 0.2, 2.0, 0.4)
    assert core.ground_change(STRAIGHT, flat(), flat(), moved, 0.35, 0.1) is None
    moved.z[moved.index(4.1, 0.1)] = 0.5
    assert core.ground_change(STRAIGHT, flat(), flat(), moved, 0.35, 0.1)[1] == pytest.approx((4.1, 0.1))
    far = [(0.0, 0.0), (14.0, 0.0)]                                                         # beyond the window of then: not known then
    moved = core.Grid(np.full((100, 100), 0.5, np.float32), 0.2, 20.4, 0.0)
    assert core.ground_change(far, flat(), flat(), moved, 0.35, 0.1) is None


# ------------------------------------------------------------------------------------------- a new way that is blocked itself
@pytest.mark.parametrize('way, t, instead_of', [(ROUND, 3.0, 'sooner'), (ROUND, 11.0, 'old')])
def test_a_new_way_that_is_blocked_farther_ahead_is_not_taken(way, t, instead_of):
    decision, why, out = choose(plan(way), plan(STRAIGHT), marks((2.4, 0.0), (2.6, 0.0)), t=t)
    assert (decision, why, out['instead_of']) == ('keep', 'new_blocked', instead_of) and out['at'] == [2.5, 0.0]


def test_a_new_way_beside_something_is_judged_with_the_body_alone():
    """0.42 m to the side: the body (0.35 m) passes. ART keeps more room; the scans may be newer than the map it planned on."""
    live = marks((2.4, -0.42), (2.6, -0.42))
    assert choose(plan(ROUND), plan(STRAIGHT), live)[:2] == ('new', 'sooner') and choose(plan(STRAIGHT), plan(ROUND), live)[1] == 'blocked'


def test_changed_ground_comes_before_what_the_scans_show():
    """Something on both ways: the robot stays. If the ground under its way has changed as well, it may not."""
    live = marks((2.4, 1.6), (2.6, 1.6), (4.0, -0.1), (4.0, 0.1))
    decision, why, out = choose(plan(STRAIGHT), plan(ROUND), live)
    assert (decision, why, out['instead_of']) == ('keep', 'new_blocked', 'blocked')
    assert choose(plan(STRAIGHT), plan(ROUND), live, now=ground(3.0, 3.4, -0.3, 0.3, 0.6))[:2] == ('new', 'ground_changed')


def test_it_is_taken_if_the_ground_of_now_changed_or_the_goal_is_another_or_the_way_is_used_up():
    live, new = marks((2.4, 1.6), (2.6, 1.6)), plan(ROUND)                                  # in the middle of ROUND
    assert choose(plan(STRAIGHT), new, live, t=11.0)[1] == 'new_blocked'
    assert choose(plan(STRAIGHT), new, live, t=11.0, now=ground(3.0, 3.4, -0.3, 0.3, 0.6))[:2] == ('new', 'ground_changed')
    assert choose(plan(STRAIGHT), new, live, t=11.0, now=ground(3.0, 3.4, -0.3, 0.3, np.nan))[:2] == ('new', 'ground_lost')
    assert choose(plan(STRAIGHT, goal=(-9.0, 0.0, 0.0)), new, live)[:2] == ('new', 'other_goal')
    assert choose(plan([(-3.0, 0.0), (0.2, 0.0)]), new, live)[:2] == ('new', 'ends')


# ------------------------------------------------------------------------------------------- between the end of a way and the goal
WALL = ground(3.0, 3.4, -2.0, 2.0, 1.0)
BEHIND = (6.0, 0.0, 0.0)                        # a goal behind it
TO_WALL, ROUND_WALL = [(0.0, 0.0), (2.2, 0.0)], [(0.0, 0.0), (3.2, 2.9), (6.0, 0.0)]


def before_the_wall(way, new, now=WALL, live=None):
    return choose(plan(way, goal=BEHIND, given=WALL), plan(new, goal=BEHIND), live, goal=BEHIND, now=now)


def test_a_way_that_ends_before_a_wall_does_not_lead_to_the_goal():
    """Straight on through the wall it would be 2.5 m shorter."""
    decision, why, out = before_the_wall(TO_WALL, ROUND_WALL)
    assert (decision, why) == ('new', 'sooner') and out['arrive_s'][0] is None and out['arrive_s'][1] > 15.0
    decision, why, out = before_the_wall(ROUND_WALL, TO_WALL)
    assert (decision, why) == ('keep', 'good') and out['arrive_s'][1] is None


def test_the_same_for_something_the_scans_show_there():
    live = marks(*[(3.2, 0.2 * k) for k in range(-8, 9)])
    assert choose(plan(TO_WALL, goal=BEHIND), plan(ROUND_WALL, goal=BEHIND), live, goal=BEHIND)[1] == 'sooner'


def test_unknown_ground_there_counts_as_free():
    unknown = ground(2.6, 9.9, -9.9, 9.9, np.nan)
    out = choose(plan(TO_WALL, goal=BEHIND, given=unknown), plan(ROUND_WALL, goal=BEHIND), goal=BEHIND, now=unknown)[2]
    assert None not in out['arrive_s'] and out['why'] == 'good'
    assert core.straight_free((9.0, 0.0), (30.0, 0.0), flat(), np.ones((100, 100)), 0.3)    # outside the map window


def test_two_ways_to_the_same_place_before_the_wall_are_compared():
    slower = [(0.0, 0.0), (1.1, 1.0), (2.3, 0.1)]
    decision, why, out = before_the_wall(TO_WALL, slower)
    assert why == 'good' and out['arrive_s'][0] < out['arrive_s'][1]
    assert before_the_wall(slower, TO_WALL)[1] == 'sooner'


def test_two_ways_that_end_at_different_places_before_it_are_not():
    assert before_the_wall(TO_WALL, [(0.0, 0.0), (2.2, 0.8)])[2]['arrive_s'] == [None, None]
    assert before_the_wall(TO_WALL, [(0.0, 0.0), (2.2, 0.8)])[:2] == ('keep', 'good')


def test_ground_is_free_up_to_the_height_the_live_check_takes_as_flat():
    slope = core.Grid(np.fromfunction(lambda i, j: 0.05 * i, (100, 100)), 0.2, 0.0, 0.0)    # 14 deg
    step = ground(3.0, 9.9, -9.9, 9.9, 0.35)
    free = np.ones((100, 100))
    assert core.straight_free((0.0, 0.0), (5.0, 0.0), slope, free, 0.3) and not core.straight_free((0.0, 0.0), (5.0, 0.0), step, free, 0.3)


# ------------------------------------------------------------------------------------------- the Navigator
def navigator(**config):
    nav = core.Navigator(core.Config(**config))
    nav.set_goal(0.0, GOAL)
    return nav


def answer(nav, t, points, robot=(0.0, 0.0)):
    nav.set_goal(t, nav.goal)
    nav.next_plan = t
    request = nav.request(t, robot, flat())
    assert nav.result(t + 0.2, request, True, points, 'ok')
    return nav.plan


@pytest.mark.parametrize('goal_side', [False, True])
def test_an_answer_that_is_not_taken_is_no_failure(goal_side):
    nav = navigator()
    nav.cfg.goal_side_timer = goal_side
    way = answer(nav, 1.0, STRAIGHT)
    for t in range(2, 11):
        answer(nav, float(t), ROUND)
        nav.keep(way)
        nav.update(t + 0.9)
        out = nav.status(t + 0.9, (0.0, 0.0))
        assert (out['state'], out['fails'], out['no_path_s'], out['unreachable'], nav.back) == ('FOLLOWING', 0, 0.0, False, 0.0)
        assert out['path_age_s'] == pytest.approx(t - 0.1)                                  # of the way it follows
    for t in (11.5, 13.0, 14.9):                                                            # ART is silent from now on
        nav.set_goal(t, GOAL)
        assert nav.may_follow(t, (0.0, 0.0))
    assert not nav.may_follow(15.1, (0.0, 0.0))                                             # path_keep_s after its last answer


@pytest.mark.parametrize('way_short, answers_short, unreachable', [(True, True, True), (True, False, False), (False, True, False)])
def test_answers_short_of_the_goal(way_short, answers_short, unreachable):
    """SKID_ART_GOAL_FIX: a way to a nearer target does not end the time without a way to the goal. Of a way that is kept counts where
    it leads; an answer for the goal itself ends that time, taken or not."""
    nav = navigator(goal_side_timer=True, no_solution_s=4.0, unreachable_s=4.0)
    for t in (0.1, 0.5, 0.9):
        nav.set_goal(t, GOAL)
        nav.next_plan = t
        nav.result(t + 0.2, nav.request(t, (0.0, 0.0), flat()), False, reason='no_solution')
    way = None
    for t in range(1, 8):
        nav.back = 1.0 if (way_short if way is None else answers_short) else 0.0
        newest = answer(nav, float(t), STRAIGHT if way is None else ROUND)
        way = way or newest
        nav.keep(way)
    assert nav.fails == (3 if way_short and answers_short else 0) and nav.unreachable(7.5) == unreachable


def test_a_goal_that_creeps_on_keeps_the_way_current():
    nav = navigator()
    way = answer(nav, 1.0, STRAIGHT)
    assert nav.set_goal(1.5, (5.5, 0.0, 0.0))
    assert nav.status(1.6, (0.0, 0.0))['state'] == 'PLANNING'                                # until ART has answered for it
    answer(nav, 2.0, ROUND)
    nav.keep(way)
    assert nav.status(2.5, (0.0, 0.0))['state'] == 'FOLLOWING' and way.goal == GOAL          # planned for the one before


def test_the_stuck_rule_looks_at_the_way_the_robot_follows():
    for keep in (True, False):
        nav, stuck = navigator(stuck_s=3.0), []
        way = answer(nav, 0.0, STRAIGHT)
        for k in range(60):
            if k % 10 == 5:
                answer(nav, 0.1 * k, [(0.0, 0.0), (0.0, 5.0)])                               # to the side: a turn, not a step, is due
                if keep:
                    nav.keep(way)
            stuck.append(nav.watch(0.1 * k, HERE))
        assert any(stuck) == keep


def test_a_new_goal_is_compared_with_where_the_way_leads_from_the_robot_on():
    corner = [(0.0, 0.0), (3.0, 0.0), (3.0, 5.0)]
    for robot, carried in ((None, False), ((3.0, 1.0), True)):
        nav = navigator(goal_switch_keep_s=4.0)
        answer(nav, 0.5, corner)
        nav.set_goal(1.0, (3.0, 9.0, 0.0), robot)
        assert (nav.plan is not None) == carried


# ------------------------------------------------------------------------------------------- the adapter
rospy = pytest.importorskip('rospy')
nav_msgs = pytest.importorskip('nav_msgs.msg')
pytest.importorskip('grid_map_msgs.msg')
import art_nav_adapter as adapter  # noqa: E402

HEIGHT = 0.467


class _Pub:
    def __init__(self):
        self.sent = []

    def publish(self, msg):
        self.sent.append(msg)


class _Art:
    """ART's plan service: answers with points (map frame)."""
    points = None

    def wait_for_service(self, timeout=None):
        pass

    def __call__(self, start, goal, tolerance):
        out = type('Answer', (), {})()
        out.plan = nav_msgs.Path()
        for x, y in self.points:
            p = adapter.PoseStamped()
            p.pose.position.x, p.pose.position.y = x, y
            out.plan.poses.append(p)
        return out


@pytest.fixture
def make():
    """make(keep_way=True, view=None): an adapter with everything on_goal, convert, step and plan use."""
    def build(keep_way=True, view=None):
        a = adapter.Adapter.__new__(adapter.Adapter)
        a.robot, a.map_frame, a.lock = 'robot2', 'robot2/map', threading.RLock()
        a.nav = core.Navigator(core.Config(target_max_m=5.0, goal_switch_keep_s=4.0))
        a.keep_way, a.live, a.view = rule() if keep_way else None, marks(), view
        a.live_close, a.live_ahead, a.live_block_s, a.look_block_s = CLOSE, 1.0, 2.0, 20.0
        a.nav_fix, a.goal_fix, a.map_watch, a.look_at_goal, a.look_length = False, False, None, False, 0.3
        a.path_cut, a.path_step, a.normal_radius, a.keep_corridor, a.keep_max, a.keep_ahead = 4.0, 0.1, 0.5, 0.15, 10.0, 2.0
        a.sensor_height, a.hole_cells, a.footprint, a.max_slope, a.slope_span = HEIGHT, 2, 4.0, 0.0, 0.4
        a.open_ahead, a.open_side, a.stuck_cmd, a.restart_s = 0.7, 0.65, 0.1, 0.0
        a.planner_failures = a.planner_restarts = 0
        a.pending = a.turned = a.following = a.command = a.last_look = a.last_stop_path = a.last_state = a.last_status = None
        a.reset_pub = a.block_pub = None
        a.failure_dir = a.refusal_dir = ''
        a.wake, a.plan_srv = threading.Event(), _Art()
        a.path_pub, a.map_pub, a.status_pub, a.target_pub, a.map_path_pub = (_Pub() for _ in range(5))
        a.events = []
        a.event = lambda name, **fields: a.events.append((name, fields))
        return a
    rospy.rostime.set_rostime_initialized(True)
    yield build
    rospy.rostime.set_rostime_initialized(False)


def height_map(grid, t):
    out = adapter.GridMap()
    out.info.header.stamp, out.info.header.frame_id, out.info.resolution = rospy.Time(t), 'robot2/map', grid.res
    out.info.pose.position.x, out.info.pose.position.y = grid.cx, grid.cy
    out.layers = ['elevation']
    data = adapter.Float32MultiArray()
    data.layout.dim = [adapter.MultiArrayDimension('column_index', grid.ny, grid.nx * grid.ny),
                       adapter.MultiArrayDimension('row_index', grid.nx, grid.nx)]
    data.data = core.array_to_layer(grid.z)
    out.data = [data]
    return out


def second(a, t, points, pose=HERE, goal=GOAL, now=None, live=None):
    """One second of the adapter: the goal, the pose, the map, its step, which asks ART, ART's answer (points), and a step after it.
    Returns the log entry of the answer, the paths that went to the follower, and the status."""
    rospy.rostime._set_rostime(rospy.Time(t))
    a.pose, a.pose_stamp = (pose[0], pose[1], HEIGHT, 0.0, 0.0, pose[2]), rospy.Time(t)
    if live is not None:
        a.live.cells = {k: [t, t, *v[2:]] for k, v in live.cells.items()}
    message = adapter.PointStamped()
    message.header.frame_id = a.map_frame
    message.point.x, message.point.y, message.point.z = goal
    a.on_goal(message)
    a.convert(height_map(now or flat(), t))
    a.step()
    request, a.pending, sent = a.pending, None, len(a.path_pub.sent)
    assert request is not None
    a.plan_srv.points = points
    a.plan(request)
    row = [fields for name, fields in a.events if name == 'plan'][-1]
    rospy.rostime._set_rostime(rospy.Time(t + 0.1))
    a.step()
    return row, a.path_pub.sent[sent:], a.nav.status(t + 0.1, pose)


def leads_to(path, pose=HERE):
    """Where a path of the follower (body frame) ends, in the map frame."""
    p, c, s = path.poses[-1].pose.position, math.cos(pose[2]), math.sin(pose[2])
    return pose[0] + c * p.x - s * p.y, pose[1] + s * p.x + c * p.y


def test_the_robot_goes_on_along_its_way(make):
    a = make()
    row, sent, _ = second(a, 100.0, STRAIGHT)
    assert (row['decision'], row['why'], row['published']) == ('new', 'no_way', True)
    way, shown = a.nav.plan, len(a.map_path_pub.sent)
    for k in range(1, 5):
        pose = (0.5 * k, 0.05, 0.2)
        row, sent, status = second(a, 100.0 + k, [(0.5 * k, 0.05), (2.5, 1.6), (5.0, 0.0)], pose)
        assert (row['decision'], row['why'], row['published']) == ('keep', 'good', False)
        assert row['age_s'] == k and row['rest_m'] == pytest.approx(5.0 - 0.5 * k, abs=0.01) and row['arrive_s'][0] < row['arrive_s'][1]
        assert a.nav.plan is way and a.following['plan'] is way
        assert len(sent) == 1 and sent[0].header.stamp == rospy.Time(100.0 + k)              # the way from here, with the new stamp
        assert leads_to(sent[0], pose) == pytest.approx((min(5.0, 0.5 * k + 4.0), 0.0), abs=0.02)
        assert (status['state'], status['fails'], status['path_age_s']) == ('FOLLOWING', 0, pytest.approx(k + 0.1))
    assert len(a.map_path_pub.sent) == shown                                                # planner_adapter/path: the way it follows


def test_it_leaves_the_way_at_the_next_answer_after_the_map_has_learnt_of_a_bar(make):
    a, bar = make(), ground(2.8, 3.2, -0.8, 0.8, 0.6)
    second(a, 100.0, STRAIGHT)
    assert second(a, 101.0, ROUND)[0]['why'] == 'good'
    row, sent, _ = second(a, 102.0, ROUND, now=bar)
    assert (row['decision'], row['why'], row['published']) == ('new', 'ground_changed', True)
    assert a.nav.plan.points.tolist() == core.polyline(ROUND).tolist() and a.following['plan'] is a.nav.plan
    assert second(a, 103.0, [(0.0, 0.0), (2.5, -1.8), (5.0, 0.0)], now=bar)[0]['why'] == 'good'      # and stays on the new one


def test_the_bar_on_ground_that_was_assumed(make):
    """Nobody had measured the ground there, so the scans leave no mark on it; ART was given the plane under the robot."""
    a, unseen = make(), ground(1.0, 3.8, -1.0, 1.0, np.nan)
    second(a, 100.0, STRAIGHT, now=unseen)
    assert a.nav.plan.given.height(3.0, 0.0) == pytest.approx(0.0, abs=0.01) and math.isnan(a.nav.plan.measured.height(3.0, 0.0))
    assert second(a, 101.0, ROUND, now=unseen)[0]['why'] == 'good'
    unseen.z[unseen.index(3.0, 0.0)] = 0.6
    assert second(a, 102.0, ROUND, now=unseen)[0]['why'] == 'ground_changed'


def test_the_bar_that_the_map_learns_of_while_art_plans(make):
    """The way was planned on the map of the call. Compared with that of its answer the bar would be nothing new."""
    a, bar = make(), ground(2.8, 3.2, -0.8, 0.8, 0.6)
    a.plan_srv.wait_for_service = lambda timeout=None: a.convert(height_map(bar, 100.1))
    second(a, 100.0, STRAIGHT)
    del a.plan_srv.wait_for_service
    assert a.grid.height(3.0, 0.0) == pytest.approx(0.6) and a.nav.plan.given.height(3.0, 0.0) == 0.0
    assert second(a, 101.0, ROUND, now=bar)[0]['why'] == 'ground_changed'


def test_a_robot_that_slipped_down_a_step_does_not_walk_back_over_it(make):
    """The step beside the way was in the map from the start, so no ground has changed. ART leads round its end, behind the robot."""
    a, step, here = make(), ground(-2.0, 9.0, -9.0, -0.5, -0.35), (1.0, -0.9, 0.0)
    second(a, 100.0, STRAIGHT, now=step)
    assert second(a, 101.0, ROUND, (0.5, 0.0, 0.0), now=step)[0]['why'] == 'good'
    row, sent, _ = second(a, 102.0, [here[:2], (-2.8, -0.9), (-2.8, 0.0), (5.0, 0.0)], here, now=step)
    assert (row['decision'], row['why'], row['published'], row['off_way_m']) == ('new', 'off_way', True, 0.9)
    assert leads_to(sent[0], here) == pytest.approx((-2.8, -0.7), abs=0.25)                  # 4 m along the way of ART


def test_one_lost_cell_is_enough_also_where_art_gets_it_filled_in(make):
    a, hole = make(), flat()
    second(a, 100.0, STRAIGHT)
    hole.z[hole.index(3.1, 0.1)] = np.nan
    row, _, _ = second(a, 101.0, ROUND, now=hole)
    assert a.grid.height(3.1, 0.1) == 0.0 and (row['decision'], row['why'], row['at']) == ('new', 'ground_lost', [3.1, 0.1])


def test_a_command_that_comes_while_it_decides_tells_the_speed(make):
    """Commands come on another thread, 50 in a second: the newest one is often younger than the moment the answer counts from.
    A robot that walks and is taken for a standing one leaves a way straight ahead for one that begins with a turn."""
    def arrives(command):
        a = make()
        second(a, 100.0, STRAIGHT)
        a.command = command
        return second(a, 101.0, STRAIGHT, (0.5, 0.0, 0.0))[0]['arrive_s'][0]
    standing = arrives(None)
    for at in (100.9, 101.0, 101.02):
        assert arrives((rospy.Time(at), 0.5)) == pytest.approx(standing - 0.8, abs=0.11)      # 0.5 m/s are there already, at 0.3 m/s2
    assert arrives((rospy.Time(99.9), 0.5)) == standing                                       # too old to say anything


def test_a_goal_that_jumps(make):
    a = make()
    second(a, 100.0, STRAIGHT)
    assert second(a, 101.0, ROUND, goal=(5.5, 0.0, 0.0))[0]['why'] == 'good'                 # it creeps on: the way stays
    assert a.nav.plan.goal_id == a.nav.goal_id == 2 and a.following['goal_id'] == 2
    row, _, status = second(a, 102.0, ROUND, goal=(8.0, 1.0, 0.0))                           # ahead: the way was good until this answer
    assert (row['decision'], row['why']) == ('new', 'other_goal') and status['state'] == 'FOLLOWING'
    row, _, _ = second(a, 103.0, [(0.0, 0.0), (-5.0, 0.0)], goal=(-8.0, 0.0, 0.0))           # behind: stopped, then as a robot without a way
    assert (row['decision'], row['why']) == ('new', 'no_way') and a.path_pub.sent[-2].poses[0].pose.position.x == 0.0


def test_a_goal_that_creeps_on_farther_does_not_stop_the_robot(make):
    """0.6 m at a time, 1.2 m in all since the way was planned: the way ends at the next answer, and the robot walks on until then."""
    a = make()
    second(a, 100.0, STRAIGHT)
    before = len(a.path_pub.sent)
    assert second(a, 101.0, ROUND, goal=(5.6, 0.0, 0.0))[0]['why'] == 'good'
    row, _, status = second(a, 102.0, ROUND, goal=(6.2, 0.0, 0.0))
    assert (row['decision'], row['why']) == ('new', 'other_goal') and status['state'] == 'FOLLOWING'
    assert all(len(path.poses) > 1 for path in a.path_pub.sent[before:])


def test_a_goal_that_jumps_is_compared_with_where_the_way_leads_from_here(make):
    """The way led away from the new goal at first; the robot is past the corner and walks towards it, so it need not stop."""
    a, here = make(), (3.0, 1.0, math.pi / 2)
    second(a, 100.0, [(0.0, 0.0), (3.0, 0.0), (3.0, 5.0)], goal=(3.0, 5.0, 0.0))
    before = len(a.path_pub.sent)
    row, _, _ = second(a, 101.0, [(3.0, 1.0), (3.0, 6.0)], here, goal=(3.0, 9.0, 0.0))
    assert row['why'] == 'other_goal' and all(len(path.poses) > 1 for path in a.path_pub.sent[before:])     # no stop


def test_a_turn_for_the_goal_before_goes_on_as_without_the_option(make):
    """SKID_ANYMAL_NAV_FIX: a new goal behind the robot on the other side. It turns on along the way of the goal before, for path_keep_s; that
    is not the way that ART has answered with, so there is nothing to judge."""
    a, (left, right) = make(), [([(0.0, 0.0), (-1.0, y), (-5.0, y)], (-5.0, y, 0.0)) for y in (3.0, -3.0)]
    a.nav_fix = True
    second(a, 100.0, left[0], goal=left[1])
    before = a.following
    for t in (101.0, 102.0, 103.0):
        row, _, _ = second(a, t, right[0], goal=right[1])
        assert (row['decision'], row['why'], row['published']) == ('keep_turning', 'no_way', False)
        assert a.following is before and a.nav.plan is not before['plan']
    row, _, _ = second(a, 105.5, right[0], goal=right[1])
    assert (row['decision'], row['why']) == ('new', 'no_way') and a.following['plan'] is a.nav.plan


def test_what_the_scans_show_between_the_end_of_the_way_and_the_goal(make):
    a, live = make(), marks(*[(3.2, 0.2 * k) for k in range(-8, 9)])
    second(a, 100.0, TO_WALL, goal=BEHIND)
    row, _, _ = second(a, 101.0, ROUND_WALL, goal=BEHIND, live=live)
    assert (row['decision'], row['why'], row['arrive_s'][0]) == ('new', 'sooner', None)


def test_a_new_way_with_something_in_its_next_metre_is_a_failure_as_before(make):
    a = make()
    second(a, 100.0, STRAIGHT)
    way, beside = a.nav.plan, [(0.0, 0.0), (0.0, 5.0)]
    row, sent, _ = second(a, 101.0, beside, live=thing(0.0, 0.9))
    assert not row['ok'] and 'live_blocked' in row and 'decision' not in row
    assert a.nav.fails == 1 and a.nav.plan is way and a.following['plan'] is way             # it goes on along the good one


def test_a_new_way_that_is_blocked_farther_ahead_is_not_a_failure(make):
    a = make()
    second(a, 100.0, ROUND)
    row, _, status = second(a, 101.0, STRAIGHT, live=marks((2.4, 0.0), (2.6, 0.0)))
    assert (row['decision'], row['why'], row['instead_of']) == ('keep', 'new_blocked', 'sooner')
    assert (status['state'], status['fails'], a.nav.back, status['unreachable']) == ('FOLLOWING', 0, 0.0, False)


def test_the_stop_for_the_next_metre_comes_first(make):
    a = make()
    second(a, 100.0, STRAIGHT)
    second(a, 101.0, ROUND)
    a.live.cells = {k: [101.5, 101.5, *v[2:]] for k, v in thing(1.0, 0.0).cells.items()}
    rospy.rostime._set_rostime(rospy.Time(101.5))
    a.step()
    assert a.events[-2][0] == 'live_stop' and a.nav.plan is None and a.following is None and len(a.path_pub.sent[-1].poses) == 1
    row, _, _ = second(a, 102.0, ROUND, live=thing(3.5, -1.0))                               # it starts as without the option
    assert (row['decision'], row['why']) == ('new', 'no_way')


def test_a_look_is_finished_first(make):
    """The way leads to the left of the robot: it stands and turns there (core.PathView) while the ground under the way changes."""
    a, left, bar = make(view=core.PathView(1.04, 0.25)), (0.0, 5.0, 0.0), ground(-1.0, 1.0, 3.0, 3.4, 0.6)
    second(a, 100.0, [(0.0, 0.0), (0.0, 5.0)], goal=left)
    way = a.nav.plan
    assert a.looking is not None and a.following['plan'] is way
    row, _, _ = second(a, 101.0, [(0.0, 0.0), (0.0, -1.0), (3.0, 0.0), (0.0, 5.0)], goal=left, now=bar)
    assert row['decision'] == 'keep_look' and 'why' not in row and not row['published']
    assert a.nav.plan is way and a.following['stamp'] == rospy.Time(101.0)
    a.looking, a.view.decide = None, lambda t, pose: ('walk', 4.0)                           # it has looked: now the ground counts
    row, _, _ = second(a, 102.0, [(0.0, 0.0), (2.0, 2.5), (0.0, 5.0)], goal=left, now=bar)
    assert (row['decision'], row['why']) == ('new', 'ground_changed')


def test_switched_off_it_decides_as_before(make):
    assert adapter.Adapter.keep_way is None
    a = make(keep_way=False)
    row, _, _ = second(a, 100.0, STRAIGHT)
    assert row['decision'] == 'new' and not {'why', 'arrive_s', 'rest_m'} & set(row)
    row, _, _ = second(a, 101.0, [(0.0, 0.0), (5.0, 0.1)])
    assert row['decision'] == 'keep' and row['deviation_m'] < 0.15 and a.nav.plan is not a.following['plan']
    row, _, _ = second(a, 102.0, ROUND)
    assert row['decision'] == 'new' and not {'why', 'arrive_s', 'rest_m'} & set(row)


def test_the_adapter_takes_the_robot_s_own_values(make, monkeypatch):
    values = {'/robot2/art_planner/robot/feet/offset/y': 0.3, '/robot2/art_planner/robot/feet/reach/y': 0.2,
              '/robot2/pathFollower/maxSpeed': 0.3, '/robot2/pathFollower/autonomySpeed': 0.3, '/robot2/pathFollower/maxYawRate': 20}
    monkeypatch.setattr(adapter.rospy, 'get_param', lambda name: values[name])
    monkeypatch.setattr(adapter.rospy, 'has_param', lambda name: name in values)
    a = make()
    a.planner_node, a.nav.cfg.goal_jump_m, a.nav.cfg.reach_m, a.live.flat = '/robot2/art_planner', 0.8, 0.4, 0.2
    keep = a.make_keep_way()
    assert (keep.goal_jump, keep.reach, keep.flat) == (0.8, 0.4, 0.2)
    assert keep.half_width == pytest.approx(0.60) and (keep.half_length, keep.left, keep.keep) == (0.6, 1.35, 10.0)
    assert (keep.follower.speed, keep.follower.yaw_rate) == (0.3, math.radians(20)) and keep.follower.look_ahead == 0.5
