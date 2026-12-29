"""When a robot that ART guides leaves its way for a new one (core.KeepWay): first the rule alone, then what the Navigator makes of
an answer that is not taken.

    python3 -m pytest -p no:cacheprovider envs/common/ros1/skid_exploration/test/test_art_keep_way.py
"""
import math
import os
import sys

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
