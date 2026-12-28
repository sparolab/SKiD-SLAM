"""Logic of the ART navigation adapter (scripts/art_nav_core.py); no ROS needed.

    python3 -m pytest -p no:cacheprovider exploration/ros1/skid_exploration/test/test_art_nav_core.py
"""
import json
import math
import os
import sys

import numpy as np
import pytest

sys.dont_write_bytecode = True
sys.path.insert(0, os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', 'scripts'))
import art_nav_core as core  # noqa: E402


def flat(n=100, res=0.2, cx=0.0, cy=0.0, z=0.0):
    return core.Grid(np.full((n, n), z, np.float32), res, cx, cy)


# ------------------------------------------------------------------------------------------------ grid maps
def test_layer_round_trip_and_axes():
    rows, cols = 4, 6                                  # x cells, y cells
    z = np.arange(rows * cols, dtype=np.float32).reshape(rows, cols)
    data = core.array_to_layer(z)
    assert np.array_equal(core.layer_to_array(data, cols, rows), z)
    # grid_map: matrix(0, 0) is the +x, +y corner and the data is column-major.
    matrix = np.asarray(data).reshape(cols, rows).T
    assert matrix[0, 0] == z[-1, -1] and matrix[rows - 1, 0] == z[0, -1] and matrix[0, cols - 1] == z[-1, 0]


def test_layer_circular_buffer_is_unwrapped():
    rows, cols = 5, 7
    z = np.random.RandomState(1).rand(rows, cols).astype(np.float32)
    matrix = np.asarray(core.array_to_layer(z)).reshape(cols, rows).T
    outer, inner = 2, 3
    stored = np.roll(matrix, (outer, inner), axis=(0, 1))     # buffer whose first row / column are outer / inner
    assert np.array_equal(core.layer_to_array(stored.T.ravel(), cols, rows, outer, inner), z)


def test_grid_index_and_height():
    g = core.Grid(np.arange(20, dtype=np.float32).reshape(4, 5), 0.5, 10.0, -3.0)
    assert g.index(9.01, -4.24) == (0, 0) and g.index(10.99, -1.76) == (3, 4)
    assert g.index(11.01, -3.0) is None and math.isnan(g.height(8.9, -3.0))
    assert g.height(10.2, -3.0) == 12.0                         # i = 2, j = 2


def test_holes_between_measured_cells_are_filled_but_the_edge_does_not_grow():
    z = np.full((40, 40), np.nan, np.float32)
    z[10:30, 10:30] = 1.0
    z[15:18, 15:18] = np.nan                                    # a 3 x 3 hole
    z[20, 2] = 2.0                                              # a lone cell outside, 7 cells away
    out, counts, _ = core.condition_map(core.Grid(z, 0.2, 0.0, 0.0), hole_cells=2, footprint_radius=0.0)
    assert np.isfinite(out[15:18, 15:18]).all() and np.allclose(out[15:18, 15:18], 1.0)
    assert counts['holes_filled'] == 9
    known = np.isfinite(out)
    assert not known[9, 10:30].any() and not known[30, 10:30].any() and not known[10:30, 9].any()
    assert known[20, 2] and not known[20, 1] and not known[20, 3:10].any()


def test_a_wide_gap_stays_unknown():
    z = np.zeros((40, 40), np.float32)
    z[:, 18:24] = np.nan                                        # 6 cells: wider than 2 x hole_cells
    out, _, _ = core.condition_map(core.Grid(z, 0.2, 0.0, 0.0), hole_cells=2, footprint_radius=0.0)
    assert not np.isfinite(out[5:35, 20:22]).any()


def test_sparse_measurements_become_a_closed_surface():
    rng = np.random.RandomState(3)
    z = np.where(rng.rand(60, 60) < 0.45, 0.3, np.nan).astype(np.float32)
    out, counts, _ = core.condition_map(core.Grid(z, 0.2, 0.0, 0.0), hole_cells=2, footprint_radius=0.0)
    assert np.isfinite(out[5:55, 5:55]).mean() > 0.99 and np.nanmax(np.abs(out - 0.3)) < 1e-5
    assert counts['measured'] < 0.5 * counts['cells'] < counts['known']


def test_footprint_is_the_plane_the_robot_stands_on():
    g = core.Grid(np.full((50, 50), np.nan, np.float32), 0.2, 0.0, 0.0)
    out, counts, _ = core.condition_map(g, robot_xy=(0.0, 0.0), ground_z=2.0, tilt=(0.0, 0.0, 0.0), footprint_radius=1.5)
    xs, ys = g.centres()
    inside = np.hypot(xs, ys) <= 1.5
    assert np.isfinite(out[inside]).all() and not np.isfinite(out[~inside]).any() and np.allclose(out[inside], 2.0)
    assert counts['footprint_filled'] == int(inside.sum())
    # Nose up by 10 deg (pitch -10 deg), heading +y: the ground rises towards +y.
    out, _, _ = core.condition_map(g, (0.0, 0.0), 2.0, (0.0, math.radians(-10.0), math.pi / 2), footprint_radius=1.5)
    assert out[g.index(0.05, 1.05)] == pytest.approx(2.0 + 1.1 * math.tan(math.radians(10.0)), abs=0.02)
    assert out[g.index(1.05, 0.05)] == pytest.approx(2.0, abs=0.02)
    # A measured cell under the robot is kept.
    z = np.full((50, 50), np.nan, np.float32)
    z[25, 25] = 5.0
    out, _, _ = core.condition_map(core.Grid(z, 0.2, 0.0, 0.0), (0.0, 0.0), 2.0, footprint_radius=1.5, hole_cells=0)
    assert out[25, 25] == 5.0


def test_footprint_plane_joins_the_measured_ground_and_is_not_seen():
    g = flat(60, 0.2, z=1.93)                                    # measured ground 7 cm below the odometry's guess
    xs, ys = g.centres()
    g.z[np.hypot(xs, ys) < 1.2] = np.nan
    out, counts, seen = core.condition_map(g, (0.0, 0.0), 2.0, footprint_radius=1.5)
    assert counts['footprint_shift_m'] == pytest.approx(-0.07, abs=1e-3)
    assert np.nanmax(out) - np.nanmin(out) < 1e-3                # no step at the edge of the footprint
    assert np.isnan(seen[30, 30]) and not core.Grid(seen, 0.2, 0.0, 0.0).known_near(0.0, 0.0, 0.5)
    assert core.Grid(out, 0.2, 0.0, 0.0).known_near(0.0, 0.0, 0.5)
    g.z[np.hypot(xs, ys) >= 1.2] = 2.9                           # a wall all round is not the ground: no shift
    out, counts, _ = core.condition_map(g, (0.0, 0.0), 2.0, footprint_radius=1.5)
    assert counts['footprint_shift_m'] == 0.0 and out[30, 30] == pytest.approx(2.0)


def test_steep_ground_is_not_traversable_but_a_gentle_slope_and_the_place_of_the_robot_are():
    g = flat(n=60)
    xs, ys = g.centres()
    z = np.where(xs > 2.0, np.minimum(0.28, (xs - 2.0) * 0.35), 0.0)       # a bank: 0.28 m in 0.8 m (19 deg)
    z = z + 0.05 * ys                                                      # on ground that slopes 3 deg
    z[(np.abs(xs + 3.0) < 0.3) & (np.abs(ys) < 0.3)] = np.nan              # a hole in the map
    bank = core.Grid(z.astype(np.float32), g.res, g.cx, g.cy)
    layer, steep = core.slope_traversability(bank, math.radians(12.0), 0.4)
    assert layer.shape == z.shape and set(np.unique(layer)) == {0.0, 1.0} and steep == int((layer == 0.0).sum())
    assert layer[bank.index(2.4, 0.0)] == 0.0 and layer[bank.index(2.4, 3.0)] == 0.0      # on the bank
    assert layer[bank.index(0.0, 0.0)] == 1.0 and layer[bank.index(4.5, 0.0)] == 1.0      # before it, on top
    assert layer[bank.index(-3.0, 0.0)] == 1.0 and layer[bank.index(-3.6, 0.0)] == 1.0    # the hole, its edge
    assert (layer[np.broadcast_to(xs, z.shape) < 1.0] == 1.0).all()
    # where the robot stands is traversable, and a limit above the bank's slope leaves all of it
    layer, _ = core.slope_traversability(bank, math.radians(12.0), 0.4, robot=(2.4, 0.0))
    assert layer[bank.index(2.4, 0.0)] == 1.0 and layer[bank.index(2.4, 3.0)] == 0.0
    # with the heading: the rectangle under the feet (0.9 m ahead and behind, 0.8 m to the sides), not more
    layer, _ = core.slope_traversability(bank, math.radians(12.0), 0.4, robot=(2.5, 0.0, math.pi / 2), open_ahead_m=0.9,
                                         open_side_m=0.3)
    assert layer[bank.index(2.5, 0.7)] == 1.0 and layer[bank.index(2.5, -0.7)] == 1.0     # ahead and behind
    assert layer[bank.index(2.5, 1.3)] == 0.0 and layer[bank.index(2.1, 0.0)] == 0.0      # beyond, to the side
    assert core.slope_traversability(bank, math.radians(25.0), 0.4)[1] == 0


def test_no_solution_asks_again_at_once_for_the_same_target():
    n, g = nav(plan_period_s=1.0, unreachable_s=8.0, no_solution_s=20.0), flat()
    t, calls = 0.0, 0
    while t < 19.5:
        n.set_goal(t, (5.0, 0.0, 0.0))
        r = n.request(t, (0.0, 0.0), g)
        if r is not None:
            calls += 1
            assert r['back'] == 0.0                              # never a nearer target
            n.result(t + 0.4, r, False, reason='no_solution')
        n.update(t)
        t += 0.1
    assert calls >= 35                                           # 0.4 s a call and 0.1 s between: not once a second
    assert n.state(19.4, (0.0, 0.0)) == ('PLANNING', 'no_solution')
    n.set_goal(20.5, (5.0, 0.0, 0.0))
    n.update(20.5)
    assert n.state(20.5, (0.0, 0.0)) == ('UNREACHABLE', 'no_solution')
    r = n.request(20.5, (0.0, 0.0), g)
    n.result(20.9, r, False, reason='no_solution')
    assert n.next_plan == pytest.approx(21.0)                    # goes on at the same pace while UNREACHABLE
    n.set_goal(21.0, (5.0, 0.0, 0.0))
    r = n.request(21.0, (0.0, 0.0), g)
    n.result(21.4, r, False, reason='invalid_goal')              # a goal ART refuses: every retry_period_s,
    assert n.next_plan == pytest.approx(24.0)                    # and a nearer target
    n.set_goal(22.5, (5.0, 0.0, 0.0))
    n.set_goal(24.0, (5.0, 0.0, 0.0))
    assert n.request(24.0, (0.0, 0.0), g)['back'] == 0.5


def test_the_robot_may_follow_only_a_valid_path_to_a_goal_that_is_still_sent():
    n, g = nav(goal_timeout_s=2.0, path_keep_s=5.0), flat()
    assert not n.may_follow(0.0, (0.0, 0.0))
    n.set_goal(0.0, (5.0, 0.0, 0.0))
    assert not n.may_follow(0.0, (0.0, 0.0))                     # no path yet
    n.result(0.5, n.request(0.0, (0.0, 0.0), g), True, [(0.0, 0.0), (5.0, 0.0)])
    assert n.may_follow(0.5, (0.0, 0.0)) and not n.may_follow(0.5, None)
    assert not n.may_follow(0.5, (4.8, 0.0))                     # reached
    assert n.may_follow(1.9, (0.0, 0.0)) and not n.may_follow(2.1, (0.0, 0.0))   # the waypoints stopped coming
    n.set_goal(2.2, (5.0, 0.0, 0.0))
    assert not n.may_follow(2.2, (0.0, 0.0))                     # after a pause the goal is a new goal: plan first
    n.result(2.6, n.request(2.2, (0.0, 0.0), g), True, [(0.0, 0.0), (5.0, 0.0)])
    for t in (3.0, 4.0, 5.0, 6.0, 7.0):
        n.set_goal(t, (5.0, 0.0, 0.0))
    assert n.may_follow(7.1, (0.0, 0.0)) and not n.may_follow(7.3, (0.0, 0.0))   # the path is too old


def test_a_target_needs_ground_that_was_seen():
    n = nav()
    g = flat()
    seen = flat()
    seen.z[60:, :] = np.nan                                      # nothing seen beyond x = 2 m
    n.set_goal(0.0, (5.0, 0.0, 0.0))
    r = n.request(0.0, (0.0, 0.0), g, seen)
    assert r['back'] > 0.0 and r['target'][0] < 2.6


def test_ground_pose_matches_the_footprint_convention():
    g = flat(60, 0.2)
    xs, ys = g.centres()
    slope = math.tan(math.radians(8.0))
    g.z[:] = (1.0 + slope * xs + 0.0 * ys).astype(np.float32)  # rising towards +x
    z, roll, pitch = g.ground_pose(0.3, 0.0, 0.0, 0.5)
    assert z == pytest.approx(1.0 + 0.3 * slope, abs=1e-3)
    assert roll == pytest.approx(0.0, abs=1e-3) and pitch == pytest.approx(-math.radians(8.0), abs=1e-3)
    z, roll, pitch = g.ground_pose(0.0, 0.0, math.pi / 2, 0.5)  # heading +y: the rise is to the right
    assert roll == pytest.approx(-math.radians(8.0), abs=1e-3) and pitch == pytest.approx(0.0, abs=1e-3)
    empty = core.Grid(np.full((10, 10), np.nan, np.float32), 0.2, 0.0, 0.0)
    z, roll, pitch = empty.ground_pose(0.0, 0.0, 0.0, 0.5)
    assert math.isnan(z) and (roll, pitch) == (0.0, 0.0)


def test_ground_pose_ignores_a_wall_next_to_the_robot():
    g = flat(60, 0.2, z=0.2)
    xs, ys = g.centres()
    g.z[np.broadcast_to(ys, g.z.shape) > 0.25] = 1.7            # a wall 0.25 m to the left
    z, roll, pitch = g.ground_pose(0.0, 0.0, 0.0, 0.5)
    assert z == pytest.approx(0.2, abs=1e-3) and abs(roll) < 1e-3 and abs(pitch) < 1e-3


# ------------------------------------------------------------------------------------------------- geometry
def test_goal_inside_the_window_is_kept_and_outside_is_clipped_on_the_line():
    g = flat(100, 0.2, cx=5.0, cy=-2.0)                         # x 5 +- 10, y -2 +- 10
    assert core.clip_to_window((5.0, -2.0), (9.0, 1.0), g, 1.0) == ((9.0, 1.0), False)
    (x, y), clipped = core.clip_to_window((5.0, -2.0), (25.0, -2.0), g, 1.0)
    assert clipped and x == pytest.approx(14.0) and y == pytest.approx(-2.0)
    (x, y), clipped = core.clip_to_window((5.0, -2.0), (25.0, 18.0), g, 1.0)
    assert clipped and x == pytest.approx(14.0) and y == pytest.approx(7.0)
    (x, y), clipped = core.clip_to_window((5.0, -2.0), (5.0, -40.0), g, 1.0)
    assert clipped and x == pytest.approx(5.0) and y == pytest.approx(-11.0)


def test_target_back():
    assert core.target_back((0.0, 0.0), (4.0, 0.0), 0.0) == (4.0, 0.0)
    assert core.target_back((0.0, 0.0), (4.0, 0.0), 1.5) == pytest.approx((2.5, 0.0))
    assert core.target_back((0.0, 0.0), (4.0, 0.0), 4.0) is None


def test_follower_path_starts_at_the_robot_is_cut_and_is_in_the_body_frame():
    path = [(0.0, 0.0), (2.0, 0.0), (2.0, 10.0)]
    # The robot has walked 1 m along the first leg and is 0.2 m to its left, heading +x.
    pts, left, off = core.follower_path(path, (1.0, 0.2, 0.0), cut_m=4.0, step_m=0.1)
    assert off == pytest.approx(0.2) and left == pytest.approx(11.0)
    assert pts[0] == pytest.approx((0.0, -0.2)) and len(pts) == 41
    assert np.hypot(*np.diff(pts, axis=0).T).sum() == pytest.approx(4.0)
    assert pts[-1] == pytest.approx((1.0, 2.8))                 # 1 m ahead, then 3 m up the second leg
    # Heading +y: the same path lies to the right and ahead.
    pts, _, _ = core.follower_path(path, (1.0, 0.2, math.pi / 2), 4.0, 0.1)
    assert pts[0] == pytest.approx((-0.2, 0.0)) and pts[-1] == pytest.approx((2.8, -1.0))
    # A path shorter than the cut ends at its last point.
    pts, left, _ = core.follower_path([(0.0, 0.0), (1.0, 0.0)], (0.0, 0.0, 0.0), 4.0, 0.3)
    assert left == pytest.approx(1.0) and pts[-1] == pytest.approx((1.0, 0.0)) and len(pts) == 5
    # Nothing left of the path, or no path at all: no points.
    assert len(core.follower_path([(0.0, 0.0), (1.0, 0.0)], (1.0, 0.0, 0.0), 4.0, 0.1)[0]) == 0
    assert len(core.follower_path([(0.0, 0.0)], (0.0, 0.0, 0.0), 4.0, 0.1)[0]) == 0
    assert len(core.follower_path([(0.0, 0.0), (float('nan'), 1.0)], (0.0, 0.0, 0.0), 4.0, 0.1)[0]) == 0


def test_path_bearing_and_opposite_turn():
    assert core.path_bearing(np.array([(0.0, 0.0), (0.2, 0.0), (0.0, 0.6)])) == pytest.approx(math.pi / 2)
    assert core.path_bearing(np.array([(0.0, 0.0), (-0.3, -0.1)])) == pytest.approx(math.atan2(-0.1, -0.3))
    assert core.path_bearing(np.zeros((0, 2))) is None
    rad = math.radians
    assert core.opposite_turn(rad(120.0), rad(-170.0))          # turning left, the new path says right about
    assert not core.opposite_turn(rad(120.0), rad(170.0))       # same side
    assert not core.opposite_turn(rad(120.0), rad(-80.0))       # the new path is not behind the robot
    assert not core.opposite_turn(rad(20.0), rad(-170.0))       # the robot was not turning round
    assert not core.opposite_turn(None, rad(-170.0)) and not core.opposite_turn(rad(120.0), None)


def test_the_supervisor_path_test_holds_for_a_follower_path():
    """cooperative_transition.ground_path_ready: frame vehicle, two poses, endpoint farther than 0.1 m from the
    first point and towards the goal."""
    path = [(3.0, 3.0), (5.0, 3.0), (5.0, 8.0)]
    pose, goal = (3.0, 3.0, math.radians(100.0)), (5.0, 8.0)
    pts, _, _ = core.follower_path(path, pose, 4.0, 0.1)
    dx, dy = goal[0] - pose[0], goal[1] - pose[1]
    gx = math.cos(pose[2]) * dx + math.sin(pose[2]) * dy
    gy = -math.sin(pose[2]) * dx + math.cos(pose[2]) * dy
    px, py = pts[-1] - pts[0]
    assert len(pts) >= 2 and math.hypot(px, py) > 0.1 and px * gx + py * gy > 0


# ------------------------------------------------------------------------------------------------ navigator
def nav(**values):
    return core.Navigator(core.Config(**values))


def test_config_rejects_unknown_keys():
    with pytest.raises(KeyError):
        core.Config(no_such_key=1)


def test_idle_planning_following_reached():
    n, g = nav(), flat()
    assert n.state(0.0, (0.0, 0.0)) == ('IDLE', 'no_goal')
    assert n.state(0.0, None) == ('IDLE', 'no_odometry')
    assert n.set_goal(10.0, (5.0, 0.0, 0.0)) is True
    assert n.state(10.0, (0.0, 0.0)) == ('PLANNING', 'first_plan')
    r = n.request(10.0, (0.0, 0.0), g)
    assert r['target'] == (5.0, 0.0) and r['back'] == 0.0 and not r['clipped']
    assert n.request(10.1, (0.0, 0.0), g) is None               # one call at a time
    assert n.result(10.6, r, True, [(0.0, 0.0), (5.0, 0.0)], duration=0.6) is True
    n.update(10.6)
    assert n.state(10.6, (0.0, 0.0)) == ('FOLLOWING', 'ok')
    s = n.status(10.6, (0.0, 0.0))
    assert s['state'] == 'FOLLOWING' and s['goal'] == [5.0, 0.0, 0.0] and s['goal_id'] == 1 and s['path_valid']
    assert s['path_age_s'] == pytest.approx(0.6) and s['stamp'] == 10.6 and s['goal_since'] == 10.0
    assert n.request(10.9, (0.5, 0.0), g) is None               # plan_period_s since the last request
    assert n.set_goal(11.0, (5.1, 0.0, 0.0)) is False           # the same goal, refreshed
    assert n.request(11.0, (0.5, 0.0), g) is not None
    assert n.state(11.0, (4.8, 0.0)) == ('REACHED', 'ok')
    assert n.state(13.5, (0.5, 0.0)) == ('IDLE', 'goal_timeout')


def test_goal_outside_the_window_is_clipped():
    n, g = nav(), flat()                                         # window +-10 m
    n.set_goal(0.0, (30.0, 0.0, 0.0))
    r = n.request(0.0, (0.0, 0.0), g)
    assert r['clipped'] and r['target'] == pytest.approx((9.0, 0.0))
    n.result(0.5, r, True, [(0.0, 0.0), (9.0, 0.0)])
    assert n.state(0.5, (0.0, 0.0)) == ('FOLLOWING', 'clipped') and n.status(0.5, (0.0, 0.0))['clipped'] is True


def test_goal_in_unknown_ground_is_approached_from_the_known_side():
    z = np.zeros((100, 100), np.float32)
    z[72:, :] = np.nan                                           # nothing known beyond x = 4.4 m
    n, g = nav(), core.Grid(z, 0.2, 0.0, 0.0)
    n.set_goal(0.0, (6.0, 0.0, 0.0))
    r = n.request(0.0, (0.0, 0.0), g)
    assert r['back'] == pytest.approx(1.5) and r['target'] == pytest.approx((4.5, 0.0))   # 0.5 m from known ground
    n.result(0.5, r, True, [(0.0, 0.0), (4.5, 0.0)])
    assert n.state(0.5, (0.0, 0.0)) == ('FOLLOWING', 'short_of_goal')
    assert n.status(0.5, (0.0, 0.0))['short_of_goal_m'] == 1.5


def test_a_refused_goal_backs_off_then_probes_towards_the_goal_again():
    n, g = nav(plan_period_s=1.0, probe_every=2), flat()
    n.set_goal(0.0, (6.0, 0.0, 0.0))
    r = n.request(0.0, (0.0, 0.0), g)
    assert n.result(0.5, r, False, reason='invalid_goal') is False
    assert n.state(0.5, (0.0, 0.0)) == ('PLANNING', 'invalid_goal')
    n.set_goal(1.0, (6.0, 0.0, 0.0))
    r = n.request(1.0, (0.0, 0.0), g)
    assert r['back'] == pytest.approx(0.5)
    n.result(1.5, r, False, reason='invalid_goal')
    n.set_goal(2.0, (6.0, 0.0, 0.0))
    r = n.request(2.0, (0.0, 0.0), g)
    assert r['back'] == pytest.approx(1.0)
    n.result(2.5, r, True, [(0.0, 0.0), (5.0, 0.0)])
    n.set_goal(3.0, (6.0, 0.0, 0.0))
    r = n.request(3.0, (0.0, 0.0), g)
    assert r['back'] == pytest.approx(1.0)                       # stays, first success counted
    n.result(3.5, r, True, [(0.0, 0.0), (5.0, 0.0)])
    n.set_goal(4.0, (6.0, 0.0, 0.0))
    r = n.request(4.0, (0.0, 0.0), g)
    assert r['back'] == pytest.approx(0.5)                       # second success: one step nearer to the goal


def test_unreachable_after_the_time_without_a_path_and_recovery():
    n, g = nav(unreachable_s=6.0, plan_period_s=1.0, retry_period_s=3.0), flat()
    robot = (0.0, 0.0)
    n.set_goal(0.0, (3.0, 0.0, 0.0))
    t, states = 0.0, []
    while t < 7.0:
        n.set_goal(t, (3.0, 0.0, 0.0))
        r = n.request(t, robot, g)
        if r is not None:
            n.result(t + 0.5, r, False, reason='invalid_goal')
        n.update(t)
        states.append(n.state(t, robot)[0])
        t += 0.5
    assert states[0] == 'PLANNING' and states[-1] == 'UNREACHABLE' and 'FOLLOWING' not in states
    assert states.index('UNREACHABLE') == 12                     # 6.0 s
    s = n.status(6.5, robot)
    assert s['unreachable'] and s['rejected_goals'] == 1 and not s['path_valid'] and s['fails'] >= 2
    # Targets down to min_target_m were tried round after round.
    assert n.rounds >= 1
    # While UNREACHABLE the retries are retry_period_s apart, and a path brings the robot back to FOLLOWING.
    n.inflight, n.next_plan = None, 7.0
    r = n.request(7.0, robot, g)
    assert r is not None and n.next_plan == pytest.approx(10.0)
    n.result(7.5, r, True, [(0.0, 0.0), (3.0, 0.0)])
    n.update(7.5)
    assert n.state(7.5, robot)[0] == 'FOLLOWING' and not n.status(7.5, robot)['unreachable']
    assert n.rejected_goals == 1


def test_a_goal_that_jitters_does_not_hide_unreachable_but_a_far_goal_starts_afresh():
    n, g = nav(unreachable_s=6.0), flat()
    robot, t = (0.0, 0.0), 0.0
    while t < 8.0:
        n.set_goal(t, (3.0 + 0.4 * (int(t) % 2), 0.0, 0.0))      # moves by 0.4 m every second: a new goal id each time
        r = n.request(t, robot, g)
        if r is not None:
            n.result(t + 0.4, r, False, reason='invalid_goal')
        n.update(t)
        t += 0.5
    assert n.goal_id > 4 and n.state(7.5, robot)[0] == 'UNREACHABLE' and n.rejected_goals == 1
    n.set_goal(8.0, (-4.0, 2.0, 0.0))
    n.update(8.0)
    assert n.state(8.0, robot) == ('PLANNING', 'first_plan') and n.fails == 0


def test_path_expires_and_a_far_new_goal_drops_it_at_once():
    n, g = nav(path_keep_s=3.0), flat()
    n.set_goal(0.0, (5.0, 0.0, 0.0))
    r = n.request(0.0, (0.0, 0.0), g)
    n.result(0.4, r, True, [(0.0, 0.0), (5.0, 0.0)])
    assert n.plan_valid(2.9) and not n.plan_valid(3.1)
    n.set_goal(1.5, (5.0, 0.0, 0.0))
    n.set_goal(3.1, (5.0, 0.0, 0.0))
    n.update(3.1)
    assert n.state(3.1, (0.0, 0.0)) == ('PLANNING', 'path_expired')
    n.result(3.2, n.request(3.1, (0.0, 0.0), g), True, [(0.0, 0.0), (5.0, 0.0)])
    n.set_goal(4.0, (5.6, 0.0, 0.0))                             # near: the path stays in use while replanning
    assert n.plan_valid(4.0) and not n.plan_current(4.0)
    assert n.state(4.0, (0.0, 0.0))[0] == 'PLANNING' and n.status(4.0, (0.0, 0.0))['path_valid']
    n.set_goal(4.2, (-5.0, 0.0, 0.0))                            # elsewhere: dropped
    assert not n.plan_valid(4.2)


def test_timeout_counts_as_a_failure_and_the_late_answer_is_dropped():
    n, g = nav(call_timeout_s=3.0, path_keep_s=3.0), flat()
    n.set_goal(0.0, (5.0, 0.0, 0.0))
    r = n.request(0.0, (0.0, 0.0), g)
    assert n.check_timeout(2.9) is False and n.check_timeout(3.1) is True and n.check_timeout(3.2) is False
    assert n.timeouts == 1 and n.fails == 1 and n.reason == 'timeout'
    assert n.request(4.0, (0.0, 0.0), g) is None                 # ART is still busy with that call
    assert n.result(39.0, r, True, [(0.0, 0.0), (5.0, 0.0)]) is False and not n.plan_valid(39.0)
    n.set_goal(39.0, (5.0, 0.0, 0.0))
    assert n.request(39.0, (0.0, 0.0), g) is not None


def test_planner_that_never_answers_becomes_unreachable():
    n, g = nav(call_timeout_s=3.0, unreachable_s=8.0), flat()
    t = 0.0
    n.set_goal(t, (5.0, 0.0, 0.0))
    assert n.request(t, (0.0, 0.0), g) is not None
    events = 0
    while t < 12.0:
        t += 0.5
        n.set_goal(t, (5.0, 0.0, 0.0))
        events += bool(n.check_timeout(t))
        assert n.request(t, (0.0, 0.0), g) is None               # one call at a time, and it is still out
    assert events == 3 and n.timeouts == 1 and n.fails == 3 and n.reason == 'timeout'
    assert n.unreachable(t) and n.state(t, (0.0, 0.0)) == ('UNREACHABLE', 'timeout')


def test_answer_for_a_goal_that_moved_away_is_dropped():
    n, g = nav(), flat()
    n.set_goal(0.0, (5.0, 0.0, 0.0))
    r = n.request(0.0, (0.0, 0.0), g)
    n.set_goal(0.3, (-5.0, 3.0, 0.0))
    assert n.result(0.6, r, True, [(0.0, 0.0), (5.0, 0.0)]) is False and n.plan is None
    r = n.request(0.6, (0.0, 0.0), g)                            # planned again at once
    assert r is not None and r['target'] == (-5.0, 3.0)


def test_hold_reports_the_stop_and_keeps_planning():
    n, g = nav(), flat()
    n.set_goal(0.0, (5.0, 0.0, 0.0))
    n.set_stop(2)
    assert n.state(0.0, (0.0, 0.0)) == ('HOLD', 'stop_2')
    r = n.request(0.0, (0.0, 0.0), g)
    assert r is not None                                         # the supervisor tests the path while the robot is held
    n.result(0.5, r, True, [(0.0, 0.0), (5.0, 0.0)])
    s = n.status(0.5, (0.0, 0.0))
    assert s['state'] == 'HOLD' and s['path_valid'] and s['stop'] == 2 and not s['unreachable']
    n.set_stop(0)
    assert n.state(0.6, (0.0, 0.0))[0] == 'FOLLOWING'


def test_no_request_without_a_map_or_a_fresh_goal_or_when_reached():
    n, g = nav(), flat()
    assert n.request(0.0, (0.0, 0.0), g) is None
    n.set_goal(0.0, (5.0, 0.0, 0.0))
    assert n.request(0.0, (0.0, 0.0), None) is None
    assert n.request(0.0, (4.9, 0.0), g) is None
    assert n.request(5.0, (0.0, 0.0), g) is None                 # goal_timeout_s
    assert n.set_goal(5.0, (float('nan'), 0.0, 0.0)) is False


def test_no_known_ground_at_all_is_a_failure_without_a_call():
    n = nav()
    g = core.Grid(np.full((100, 100), np.nan, np.float32), 0.2, 0.0, 0.0)
    n.set_goal(0.0, (5.0, 0.0, 0.0))
    assert n.request(0.0, (0.0, 0.0), g) is None
    assert n.calls == 0 and n.fails == 1 and n.reason == 'no_known_ground' and n.rounds == 1


# ------------------------------------------------------------------------------- same route, goal switch, look
def test_path_deviation_of_the_same_route_a_side_step_and_a_longer_path():
    old = np.array([[0.1 * i, 0.0] for i in range(41)])                    # 4 m straight ahead
    assert core.path_deviation(old, old, 2.0) == pytest.approx(0.0)
    wiggle = np.array([[0.1 * i, 0.1 * math.sin(0.1 * i * math.pi)] for i in range(41)])
    assert core.path_deviation(wiggle, old, 2.0) == pytest.approx(0.1, abs=0.01)
    side = np.array([[0.1 * i, 0.1 * i * math.tan(math.radians(16.0))] for i in range(41)])
    assert core.path_deviation(side, old, 2.0) == pytest.approx(2.0 * math.tan(math.radians(16.0)), abs=0.03)
    # only the part ahead_m counts ...
    late = np.array([[0.1 * i, 0.0 if i <= 25 else 0.1 * (i - 25)] for i in range(41)])
    assert core.path_deviation(late, old, 2.0) == pytest.approx(0.0)
    assert core.path_deviation(late, old, 4.0) > 0.9
    # ... and a path that goes on where the old one ends is not the same route
    short = old[:6]                                                         # 0.5 m left
    assert core.path_deviation(old, short, 2.0) == pytest.approx(1.5, abs=0.01)
    assert core.path_deviation(old, np.zeros((0, 2)), 2.0) == float('inf')


def test_look_path_turns_the_follower_without_letting_it_walk():
    points = core.look_path(math.radians(120.0), 0.3)
    assert len(points) == 2 and points[0] == (0.0, 0.0)
    assert math.hypot(*points[1]) == pytest.approx(0.3)                    # beyond stopDisThre 0.2: it turns
    assert math.atan2(points[1][1], points[1][0]) == pytest.approx(math.radians(120.0))
    assert math.hypot(*points[1]) - 0.2 <= 0.1 + 1e-9                      # and can walk 0.1 m at most


def test_look_bearing_only_without_a_path_after_a_failure_and_with_hysteresis():
    nav = core.Navigator(core.Config())
    grid = flat()
    pose = (0.0, 0.0, 0.0)
    assert nav.look_bearing(0.0, pose) is None                             # no goal
    nav.set_goal(0.0, (-3.0, 0.0, 0.0))                                    # straight behind
    assert nav.look_bearing(0.0, pose) is None                             # nothing has failed yet
    request = nav.request(0.0, pose[:2], grid)
    nav.result(0.3, request, False, reason='invalid_goal')
    bearing = nav.look_bearing(0.4, pose)
    assert bearing is not None and abs(abs(bearing) - math.pi) < 1e-6 and nav.looking
    assert nav.status(0.4, pose[:2])['looking'] is True
    # turned to 0.3 rad off: goes on (stop threshold 0.2), 0.15 rad off: done, and not again below 0.35
    assert nav.look_bearing(0.5, (0.0, 0.0, math.pi - 0.3)) == pytest.approx(0.3)
    assert nav.look_bearing(0.6, (0.0, 0.0, math.pi - 0.15)) is None and not nav.looking
    assert nav.look_bearing(0.7, (0.0, 0.0, math.pi - 0.3)) is None
    assert nav.look_bearing(0.8, (0.0, 0.0, math.pi - 0.5)) == pytest.approx(0.5)
    # never under a stop, never with a path, never when the goal went silent
    nav.set_stop(1)
    assert nav.look_bearing(0.9, pose) is None
    nav.set_stop(0)
    nav.set_goal(1.0, (-3.0, 0.0, 0.0))
    request = nav.request(1.5, pose[:2], grid)
    nav.result(1.8, request, True, [(0.0, 0.0), (-1.0, 0.5), (-3.0, 0.0)])
    assert nav.may_follow(1.9, pose[:2]) and nav.look_bearing(1.9, pose) is None
    nav2 = core.Navigator(core.Config())
    nav2.set_goal(0.0, (-3.0, 0.0, 0.0))
    nav2.result(0.3, nav2.request(0.0, pose[:2], grid), False, reason='no_solution')
    assert nav2.look_bearing(0.4, pose) is not None
    assert nav2.look_bearing(0.4 + nav2.cfg.goal_timeout_s + 0.1, pose) is None


def test_goal_switch_keeps_the_old_path_until_there_is_a_new_one_only_when_configured():
    grid = flat()
    robot = (0.0, 0.0)
    for keep in (0.0, 1.5):
        nav = core.Navigator(core.Config(goal_switch_keep_s=keep))
        nav.set_goal(0.0, (3.0, 0.0, 0.0))
        nav.result(0.3, nav.request(0.0, robot, grid), True, [(0.0, 0.0), (3.0, 0.0)])
        assert nav.may_follow(0.5, robot)
        nav.set_goal(1.0, (3.0, 4.0, 0.0))                                 # a jump of 4 m, 0.93 rad off the path
        assert nav.may_follow(1.1, robot) is (keep > 0.0)
        assert nav.state(1.1, robot)[0] == 'PLANNING' and nav.status(1.1, robot)['path_valid'] is (keep > 0.0)
        if keep > 0.0:
            assert not nav.may_follow(1.0 + keep + 0.1, robot)             # no path in time: stand
            # a failed answer for the new goal does not end it
            other = core.Navigator(core.Config(goal_switch_keep_s=keep))
            other.set_goal(0.0, (3.0, 0.0, 0.0))
            other.result(0.3, other.request(0.0, robot, grid), True, [(0.0, 0.0), (3.0, 0.0)])
            other.set_goal(1.0, (3.0, 4.0, 0.0))
            request = other.request(1.0, robot, grid)
            assert request is not None and other.may_follow(1.2, robot)
            other.result(1.3, request, False, reason='invalid_goal')
            assert other.may_follow(1.31, robot) and other.look_bearing(1.31, (0.0, 0.0, 0.0)) is None
            # and a path for the new goal replaces the old one
            request = other.request(1.5, robot, grid)
            other.result(1.8, request, True, [(0.0, 0.0), (1.0, 2.0), (3.0, 4.0)])
            assert other.may_follow(1.9, robot) and other.state(1.9, robot)[0] == 'FOLLOWING'
            assert other.carry_until is None and other.plan.goal_id == other.goal_id
            # a goal the old path does not lead to: dropped at once
            behind = core.Navigator(core.Config(goal_switch_keep_s=keep))
            behind.set_goal(0.0, (3.0, 0.0, 0.0))
            behind.result(0.3, behind.request(0.0, robot, grid), True, [(0.0, 0.0), (3.0, 0.0)])
            behind.set_goal(1.0, (-3.0, 2.0, 0.0))
            assert not behind.may_follow(1.1, robot)


def test_target_is_at_most_target_max_m_ahead_and_moves_on_with_the_robot():
    n, g = nav(target_max_m=5.0), flat()
    n.set_goal(0.0, (9.0, 0.0, 0.0))
    r = n.request(0.0, (0.0, 0.0), g)
    assert r['target'] == pytest.approx((5.0, 0.0)) and r['back'] == pytest.approx(4.0)
    assert n.result(0.3, r, True, [(0.0, 0.0), (5.0, 0.0)])
    assert n.state(0.4, (0.0, 0.0)) == ('FOLLOWING', 'short_of_goal')
    n.set_goal(1.1, (9.0, 0.0, 0.0))
    r = n.request(1.1, (1.0, 0.0), g)
    assert r['target'] == pytest.approx((6.0, 0.0)) and r['refused'] == 0.0
    n.result(1.3, r, True, [(1.0, 0.0), (6.0, 0.0)])
    n.set_goal(2.2, (9.0, 0.0, 0.0))
    r = n.request(2.2, (5.0, 0.0), g)                              # within reach: the goal itself
    assert r['target'] == pytest.approx((9.0, 0.0)) and r['back'] == 0.0
    # a refusal at the capped target is remembered as a place, a success one step nearer forgets one step
    n = nav(target_max_m=5.0, probe_every=1)
    n.set_goal(0.0, (9.0, 0.0, 0.0))
    r = n.request(0.0, (0.0, 0.0), g)
    n.result(0.2, r, False, reason='invalid_goal')
    r = n.request(0.35, (0.0, 0.0), g)
    assert r['target'] == pytest.approx((4.5, 0.0)) and r['refused'] == pytest.approx(4.5)
    n.result(0.5, r, True, [(0.0, 0.0), (4.5, 0.0)])
    assert n.back == pytest.approx(4.0)


def test_in_front_of_a_wall_the_goal_itself_is_asked_for_again_and_again():
    # ART: no path in plan_time to a goal 3 m away (behind a wall), nor to the targets before it
    n, g = nav(no_solution_tries=2, no_solution_step_m=1.0, goal_retry_calls=4), flat()
    t, targets = 0.0, []

    def call(ok=False, reason='no_solution'):
        nonlocal t
        n.set_goal(t, (3.0, 0.0, 0.0))
        r = n.request(t, (0.0, 0.0), g)
        t += 0.35
        if r is None:
            return None
        targets.append(round(r['target'][0], 2))
        n.result(t - 0.15, r, ok, [(0.0, 0.0), r['target']] if ok else None, reason=reason)
        return r
    for _ in range(6):
        call()
    assert targets == [3.0, 3.0, 2.0, 2.0, 1.0, 1.0]
    assert call() is None and n.patient == 4                       # no target left: the goal itself, 4 times
    for _ in range(4):
        call()
    assert targets[6:] == [3.0] * 4 and n.patient == 0
    for _ in range(3):
        call()
    assert targets[10:] == [3.0, 3.0, 2.0]                         # then the ladder again
    # a path in one of those calls ends it
    n, t, targets = nav(no_solution_tries=2, goal_retry_calls=4), 0.0, []
    for _ in range(6):
        call()
    assert call() is None
    call()
    assert call(ok=True) is not None and n.patient == 0 and n.state(t, (0.0, 0.0)) == ('FOLLOWING', 'ok')
    # with target_max_m the far target is the point that far ahead, not the goal
    n, t, targets = nav(no_solution_tries=2, no_solution_step_m=1.0, goal_retry_calls=3, target_max_m=5.0), 0.0, []

    def far_call():
        nonlocal t
        n.set_goal(t, (8.0, 0.0, 0.0))
        r = n.request(t, (0.0, 0.0), g)
        t += 0.35
        if r is not None:
            targets.append(round(r['target'][0], 2))
            n.result(t - 0.15, r, False, None, reason='no_solution')
        return r
    while far_call() is not None:
        pass
    assert targets[:4] == [5.0, 5.0, 4.0, 4.0] and n.patient == 3
    for _ in range(4):
        far_call()
    assert targets[-4:] == [5.0, 5.0, 5.0, 5.0] and n.patient == 0
    # a refusal ends it too, and without the setting there is no such round
    n, t, targets = nav(no_solution_tries=2, goal_retry_calls=4), 0.0, []
    for _ in range(6):
        call()
    assert call() is None
    call(reason='invalid_goal')
    assert n.patient == 0
    n, t, targets = nav(no_solution_tries=2), 0.0, []
    for _ in range(6):
        call()
    assert call() is None and n.patient == 0
    for _ in range(9):                                             # the next round after plan_period_s
        call()
    assert targets[6:9] == [3.0, 3.0, 2.0]


def test_a_robot_that_does_not_get_on_closes_the_place_ahead():
    n, g = nav(stuck_s=10.0, stuck_move_m=1.0, block_ahead_m=1.6, block_radius_m=0.7, block_side_m=1.2, block_s=120.0), flat()

    def follow(t0, seconds, pose, moving=0.0, walking=True):
        stuck, t, x = False, t0, pose[0]
        while t < t0 + seconds:
            n.set_goal(t, (6.0, 0.0, 0.0))
            r = n.request(t, (x, pose[1]), g)
            if r is not None:
                n.result(t + 0.05, r, True, [(x, pose[1]), (6.0, 0.0)])
            stuck = n.watch(t, (x, pose[1], pose[2]), walking) or stuck
            t, x = t + 0.1, x + moving * 0.1
        return stuck, t, x
    stuck, t, x = follow(0.0, 9.0, (0.0, 0.0, 0.0), moving=0.3)       # walking: never stuck
    assert not stuck and n.stuck_events == 0
    stuck, t, _ = follow(t, 6.0, (x, 0.0, 0.0))                       # walking on the spot for 6 s: not yet
    assert not stuck
    stuck, t, _ = follow(t, 12.0, (x, 0.0, 0.0), walking=False)       # told to stand (tilt stop of the follower)
    assert not stuck and n.stuck_events == 0
    stuck, t, _ = follow(t, 4.5, (x, 0.0, 0.0))
    assert stuck and n.stuck_events == 1 and n.status(t, (x, 0.0))['blocked_places'] == 1
    blocks = n.status(t, (x, 0.0))['blocks']                       # x, y, radius, number of the stuck event
    assert len(blocks) == len(n.blocks) and all(b[3] == 1 and b[4] == 'stuck' and b[2] == n.cfg.block_radius_m
                                               for b in blocks)
    (bx, by, radius), left, right = n.open_blocks(t)
    assert (bx, by, radius) == pytest.approx((x + 1.6, 0.0, 0.7))
    assert left == pytest.approx((x + 1.6, 1.2, 0.7)) and right == pytest.approx((x + 1.6, -1.2, 0.7))
    layer, closed = core.slope_traversability(g, 0.0, robot=(x, 0.0, 0.0), blocks=n.open_blocks(t))
    assert closed > 0 and layer[g.index(x + 1.6, 0.0)] == 0.0 and layer[g.index(x + 1.6, 1.7)] == 0.0
    assert layer[g.index(x + 1.6, 2.2)] == 1.0 and layer[g.index(x + 0.5, 1.5)] == 1.0
    assert layer[g.index(x + 2.1, 0.0)] == 0.0 and layer[g.index(x + 1.2, 0.5)] == 0.0
    assert layer[g.index(x + 0.7, 0.0)] == 1.0                        # the robot's own place stays open
    assert n.open_blocks(t + 121.0) == []                             # open again after block_s
    # 0.4 m to and fro before a bank, and creeping up a slope at 0.08 m/s, are stuck as well
    n = nav(stuck_s=10.0, stuck_move_m=1.0)
    stuck, t, x = False, 0.0, 0.0
    while t < 14.0 and not stuck:
        stuck, t, x = follow(t, 2.0, (x, 0.0, 0.0), moving=0.2 if int(t / 2.0) % 2 == 0 else -0.2)
    assert stuck and 10.0 <= t <= 12.5
    n = nav(stuck_s=10.0, stuck_move_m=1.0)
    assert follow(0.0, 11.0, (0.0, 0.0, 0.0), moving=0.08)[0]
    n = nav(stuck_s=10.0, stuck_move_m=1.0)
    assert not follow(0.0, 30.0, (0.0, 0.0, 0.0), moving=0.15)[0]      # slow, but it gets on
    # turning in place (the path is off the heading), a stop and no path are not "stuck"
    n = nav(stuck_s=10.0)
    assert not follow(0.0, 15.0, (0.0, 0.0, 1.2))[0]
    n = nav(stuck_s=10.0)
    n.set_stop(2)
    assert not follow(0.0, 15.0, (0.0, 0.0, 0.0))[0]
    n = nav()                                                          # not configured
    assert not follow(0.0, 15.0, (0.0, 0.0, 0.0))[0] and n.open_blocks(15.0) == []


def test_no_solution_twice_moves_the_target_nearer_when_configured():
    n, g = nav(no_solution_tries=2, no_solution_step_m=1.0), flat()
    n.set_goal(0.0, (6.0, 0.0, 0.0))
    t, targets = 0.0, []
    for _ in range(5):
        n.set_goal(t, (6.0, 0.0, 0.0))
        r = n.request(t, (0.0, 0.0), g)
        targets.append(round(r['target'][0], 2))
        n.result(t + 0.2, r, False, reason='no_solution')
        t += 0.35                                                  # asked again at once
    assert targets == [6.0, 6.0, 5.0, 5.0, 4.0]
    n.set_goal(t, (6.0, 0.0, 0.0))
    r = n.request(t, (0.0, 0.0), g)
    assert n.result(t + 0.2, r, True, [(0.0, 0.0), (4.0, 0.0)]) and n.state(t + 0.3, (0.0, 0.0))[1] == 'short_of_goal'
    # without the setting: the same target for ever
    n, targets = nav(), []
    n.set_goal(0.0, (6.0, 0.0, 0.0))
    for k in range(4):
        r = n.request(0.35 * k, (0.0, 0.0), g)
        targets.append(r['target'][0])
        n.result(0.35 * k + 0.2, r, False, reason='no_solution')
    assert targets == [6.0] * 4


def test_no_path_to_any_target_on_the_way_starts_again_at_the_far_end():
    n, g = nav(no_solution_tries=1, no_solution_step_m=2.0, min_target_m=0.8), flat()
    n.set_goal(0.0, (4.0, 0.0, 0.0))
    t, targets = 0.0, []
    for _ in range(6):
        r = n.request(t, (0.0, 0.0), g)
        if r is None:
            targets.append(None)
            t = n.next_plan + 0.01
            continue
        targets.append(round(r['target'][0], 2))
        n.result(t + 0.2, r, False, reason='no_solution')
        t += 0.35
    assert targets[:3] == [4.0, 2.0, None] and targets[3] == 4.0 and n.reason == 'no_solution' and n.rounds >= 1


def test_a_refused_goal_is_asked_again_at_once_and_a_goal_that_crept_on_keeps_the_back_off():
    n, g = nav(plan_period_s=1.0), flat()
    n.set_goal(0.0, (6.0, 0.0, 0.0))
    r = n.request(0.0, (0.0, 0.0), g)
    n.result(0.2, r, False, reason='invalid_goal')
    assert n.next_plan == pytest.approx(0.3)                     # not one plan_period_s later
    n.set_goal(0.35, (6.0, 0.0, 0.0))
    r = n.request(0.35, (0.0, 0.0), g)
    assert r['back'] == pytest.approx(0.5)
    n.result(0.5, r, True, [(0.0, 0.0), (5.5, 0.0)])
    assert n.next_plan == pytest.approx(1.35)                    # a path: the normal period
    n.set_goal(1.0, (6.4, 0.1, 0.0))                             # the look-ahead point crept on by 0.4 m
    assert n.goal_id == 2
    r = n.request(1.0, (0.0, 0.0), g)                            # a new goal is planned for at once
    assert r['back'] == pytest.approx(0.5)                       # the same ground: still short of the goal
    n.result(1.5, r, True, [(0.0, 0.0), (5.9, 0.1)])
    n.set_goal(2.0, (0.0, 7.0, 0.0))                             # elsewhere: from the goal itself again
    r = n.request(2.3, (0.0, 0.0), g)
    assert r['back'] == 0.0


def slope_grid(roll_deg, size=8.0, res=0.1, hole=None):
    """ground falling to the south (negative y) by roll_deg: heading east, the right side is the low side"""
    n = int(size / res)
    ys = (np.arange(n) + 0.5) * res - size / 2
    z = np.tile(ys * math.tan(math.radians(roll_deg)), (n, 1))
    if hole is not None:
        xs = (np.arange(n) + 0.5) * res - size / 2
        z[np.hypot(xs[:, None] - hole[0], ys[None, :] - hole[1]) <= hole[2]] = np.nan
    return core.Grid(z, res, 0.0, 0.0)


def test_footprint_tilt_is_the_plane_under_the_four_feet():
    g = slope_grid(6.0)
    roll, pitch = core.footprint_tilt(g, 0.0, 0.0, 0.0, 0.45, 0.30, 0.15)            # heading east: across the slope
    assert math.degrees(roll) == pytest.approx(6.0, abs=0.2) and math.degrees(pitch) == pytest.approx(0.0, abs=0.2)
    roll, pitch = core.footprint_tilt(g, 0.0, 0.0, math.pi, 0.45, 0.30, 0.15)        # heading west: the left is low
    assert math.degrees(roll) == pytest.approx(-6.0, abs=0.2)
    roll, pitch = core.footprint_tilt(g, 0.0, 0.0, math.pi / 2, 0.45, 0.30, 0.15)    # heading north: up the slope
    assert math.degrees(roll) == pytest.approx(0.0, abs=0.2) and math.degrees(pitch) == pytest.approx(-6.0, abs=0.2)
    assert core.footprint_tilt(slope_grid(6.0, hole=(0.45, -0.30, 0.3)), 0.0, 0.0, 0.0, 0.45, 0.30, 0.15) is None
    roll, _ = core.footprint_tilt(slope_grid(6.0, hole=(0.45, -0.30, 0.2)), 0.0, 0.0, 0.0, 0.45, 0.30, 0.3)
    assert math.degrees(roll) == pytest.approx(6.0, abs=1.0)        # a small hole under a foot: the cells round it
    assert core.footprint_tilt(g, 3.9, 0.0, 0.0, 0.45, 0.30, 0.15) is None           # the front feet are off the map


def test_a_path_across_a_slope_is_refused_and_the_place_closed():
    g = slope_grid(6.0)
    east = [(0.0, 0.0), (3.0, 0.0)]
    n = core.Navigator(core.Config(footprint_roll_deg=4.0, block_s=120.0))
    n.set_goal(0.0, (3.0, 0.0, 0.0))
    r = n.request(0.0, (0.0, 0.0), g)
    r['grid'] = g                                                 # the node attaches the map the path was planned on
    assert not n.result(0.4, r, True, east)
    assert n.reason == 'cross_slope' and n.plan is None and n.slope_events == 1
    assert n.path_roll_deg == pytest.approx(6.0, abs=0.2)
    x, y, radius, until, number, kind = n.blocks[0]
    assert kind == 'slope' and radius == 0.5 and until == pytest.approx(120.4) and 0.6 <= x <= 0.9 and y == 0.0
    assert n.status(0.5, (0.0, 0.0))['slope_events'] == 1 and n.status(0.5, (0.0, 0.0))['blocks'][0][4] == 'slope'
    r = n.request(1.0, (0.0, 0.0), g)
    r['grid'] = g
    assert not n.result(1.4, r, True, east) and len(n.blocks) == 1          # the same pose: one disc
    # the limit above the slope, a path up the slope, or no limit: accepted, and the cross slope is reported
    for cfg, path, goal, roll in ((dict(footprint_roll_deg=8.0), east, (3.0, 0.0, 0.0), 6.0),
                                  (dict(footprint_roll_deg=4.0), [(0.0, 0.0), (0.0, 3.0)], (0.0, 3.0, 0.0), 0.0),
                                  (dict(), east, (3.0, 0.0, 0.0), 6.0)):
        m = core.Navigator(core.Config(**cfg))
        m.set_goal(0.0, goal)
        r = m.request(0.0, (0.0, 0.0), g)
        r['grid'] = g
        assert m.result(0.4, r, True, path) and not m.blocks
        assert abs(m.path_roll_deg) == pytest.approx(roll, abs=0.2)
    assert m.path_climb_deg == pytest.approx(0.0, abs=0.2) and m.path_ground['roll_at'][2] == pytest.approx(0.0)
    # the rise ahead: north is up the slope, south is down it
    for limit, path, goal, accepted in ((4.0, [(0.0, 0.0), (0.0, 3.0)], (0.0, 3.0, 0.0), False),
                                        (8.0, [(0.0, 0.0), (0.0, 3.0)], (0.0, 3.0, 0.0), True),
                                        (4.0, [(0.0, 0.0), (0.0, -3.0)], (0.0, -3.0, 0.0), True)):
        m = core.Navigator(core.Config(footprint_climb_deg=limit))
        m.set_goal(0.0, goal)
        r = m.request(0.0, (0.0, 0.0), g)
        r['grid'] = g
        assert m.result(0.4, r, True, path) == accepted
        assert m.path_climb_deg == pytest.approx(6.0 if path[1][1] > 0 else 0.0, abs=0.2)
        assert accepted or (m.reason == 'cross_slope' and m.blocks[0][5] == 'slope')


def test_a_path_with_a_foot_over_unknown_ground_is_refused_only_with_the_limit_on():
    g = slope_grid(1.0, hole=(1.8, -0.5, 0.6))                    # unseen ground beside the route, 1.8 m ahead
    east = [(0.0, 0.0), (3.0, 0.0)]
    for limit, accepted in ((4.0, False), (0.0, True)):
        n = core.Navigator(core.Config(footprint_roll_deg=limit))
        n.set_goal(0.0, (3.0, 0.0, 0.0))
        r = n.request(0.0, (0.0, 0.0), g)
        r['grid'] = g
        assert n.result(0.4, r, True, east) == accepted
        if not accepted:
            assert n.reason == 'cross_slope' and n.blocks[0][5] == 'slope' and 1.2 <= n.blocks[0][0] <= 2.4


# ------------------------------------------------------------------------------------------------ TARE reset
def test_reset_pacer_one_reset_per_period_while_unreachable():
    pacer = core.ResetPacer(10.0)
    times = [round(0.1 * k, 1) for k in range(0, 351)]            # 35 s stuck, 10 Hz like the adapter's timer
    resets = [t for t in times if pacer.due('UNREACHABLE', t)]
    assert resets == [0.0, 10.0, 20.0, 30.0]


def test_reset_pacer_rearms_after_another_state():
    pacer = core.ResetPacer(10.0)
    assert pacer.due('UNREACHABLE', 0.0)
    assert not pacer.due('UNREACHABLE', 5.0)
    assert not pacer.due('FOLLOWING', 6.0)
    assert pacer.due('UNREACHABLE', 7.0)                           # entering the state again: at once
    assert not any(pacer.due(state, 8.0) for state in ('PLANNING', 'IDLE', 'REACHED', 'HOLD'))


# ------------------------------------------------------------------------------------------------ TARE block
def _inside(polygon, x, y):
    """Ray cast, as TARE's misc_utils::PointInPolygon."""
    inside = False
    for i in range(len(polygon)):
        (x1, y1), (x2, y2) = polygon[i - 1][:2], polygon[i][:2]
        if (y1 > y) != (y2 > y) and x < (x2 - x1) * (y - y1) / (y2 - y1) + x1:
            inside = not inside
    return inside


def test_blocked_goals_disc_around_the_goal_given_up():
    blocks = core.BlockedGoals(1.5)
    assert blocks.add((3.0, -7.8, 0.4), (0.0, 0.0))
    points = blocks.polygon()
    assert len(points) == 12 and all(p[2] == 0.0 for p in points)
    assert _inside(points, 3.0, -7.8)
    assert _inside(points, 3.0 + 1.45, -7.8) and _inside(points, 3.0, -7.8 - 1.45)
    assert not _inside(points, 3.0 + 1.7, -7.8) and not _inside(points, 0.0, 0.0)


def test_blocked_goals_not_where_the_robot_stands_nor_twice():
    blocks = core.BlockedGoals(1.5)
    assert not blocks.add((1.25, 0.0), (0.0, 0.0))         # the robot within radius + 0.5 m: its own place stays
    assert not blocks.add(None, (0.0, 0.0))
    assert not blocks.add((float('nan'), 0.0), (0.0, 0.0))
    assert blocks.add((5.0, 0.0), (0.0, 0.0))
    assert not blocks.add((5.8, 0.4), (0.0, 0.0))           # inside the disc already blocked
    assert blocks.add((5.0, 4.0), None)                     # no fresh pose: still blocked
    points = blocks.polygon()
    ids = sorted(set(p[2] for p in points))
    assert ids == [0.0, 1.0]                                # one polygon per disc, told apart by z
    assert _inside([p for p in points if p[2] == 1.0], 5.0, 4.0)
    assert not core.BlockedGoals(0.0).add((5.0, 0.0), (0.0, 0.0))   # radius 0: nothing is blocked


def test_blocked_goals_follow_the_reset_moments():
    """The adapter blocks at the moments of the TARE reset: entering UNREACHABLE and every period while it lasts.
    The same waypoint (TARE sent (3.0, -7.8) 92 times in a recorded run) is blocked once."""
    pacer, blocks = core.ResetPacer(10.0), core.BlockedGoals(1.5)
    added = [t for t in [round(0.1 * k, 1) for k in range(0, 351)]
             if pacer.due('UNREACHABLE', t) and blocks.add((3.0, -7.8), (7.0, -2.0))]
    assert added == [0.0] and len(blocks.centres) == 1


# ---------------------------------------------------------------- refusal logging (logging only)
# The line art_planner logs on INVALID_GOAL (patches/art_planner.patch: goal_check.h; the same string is the golden
# line of art_planner's test_goal_check.cpp), as it appears in rosout.log.
GOAL_CHECK_LINE = ('1.5 WARN /robot2/art_planner [planner_ros.cpp:219(planService)] [topics: /rosout] '
                   'art_goal_check {"goal":[3.904,-0.421,-0.600,1.200],"inside":true,"body_ok":true,"feet":[{"ok":false,"cells":24,"unknown":10,"masked":0},{"ok":true,"cells":24,"unknown":0,"masked":0},{"ok":true,"cells":24,"unknown":0,"masked":2},{"ok":false,"cells":24,"unknown":24,"masked":0}],"samples":16,"samples_body_fail":0,"samples_feet_fail":15,"samples_ok":1}')


def test_goal_check_line_parses():
    c = core.parse_goal_check(GOAL_CHECK_LINE)
    assert c is not None
    assert c['goal'] == [3.904, -0.421, -0.6, 1.2] and c['inside'] is True and c['body_ok'] is True
    assert [f['ok'] for f in c['feet']] == [False, True, True, False]
    assert [f['unknown'] for f in c['feet']] == [10, 0, 0, 24] and c['feet'][2]['masked'] == 2
    assert (c['samples'], c['samples_body_fail'], c['samples_feet_fail'], c['samples_ok']) == (16, 0, 15, 1)
    assert core.parse_goal_check('1.5 WARN something else') is None
    assert core.parse_goal_check('art_goal_check {broken') is None


def test_refusal_crop_is_small_and_keeps_unknown():
    z = np.full((100, 100), np.nan)
    z[:, :60] = 0.25
    g = core.Grid(z, 0.1, 0.0, 0.0)
    crop = core.refusal_crop(g, g, (0.95, 0.05), half_m=2.0)
    assert crop['z'].dtype == np.float16 and crop['z'].shape == (41, 41) and crop['seen'].shape == (41, 41)
    assert np.isnan(crop['z']).any() and np.isfinite(crop['z']).any()
    assert abs(crop['x0'] - (-1.1)) < 1e-9 and abs(crop['y0'] - (-2.0)) < 1e-9
    assert core.refusal_crop(None, None, (0.0, 0.0)) is None
    assert core.refusal_crop(g, g, (50.0, 50.0)) is None


def test_rate_limit():
    r = core.RateLimit(10.0)
    assert r(0.0) and not r(5.0) and r(10.0) and not r(19.9) and r(20.0)
    assert not core.RateLimit(0.0)(0.0)


# ---------------------------------------------------------------- SKID_ART_GOAL_FIX
def test_no_valid_goal_is_unreachable_after_min_fails_rounds_not_after_unreachable_s():
    """ART's own goal test (~valid_goal) found no valid pose near the target: reported after min_fails rounds
    (plan_period_s apart), where invalid_goal answers back off 0.5 m at a time for unreachable_s (a recorded run: 25
    refusals in 20 s before UNREACHABLE)."""
    def run(reason):
        n, g = nav(unreachable_s=8.0, plan_period_s=1.0, retry_period_s=3.0, min_fails=2), flat()
        robot, t, calls = (0.0, 0.0), 0.0, 0
        while t < 12.0:
            n.set_goal(t, (1.5, 0.0, 0.0))
            r = n.request(t, robot, g)
            if r is not None:
                calls += 1
                n.result(t + 0.1, r, False, reason=reason)
            n.update(t)
            if n.state(t, robot)[0] == 'UNREACHABLE':
                return t, calls
            t += 0.1
        return None, calls
    t_fix, calls_fix = run(core.NO_VALID_GOAL)
    t_old, calls_old = run('invalid_goal')
    assert t_fix is not None and t_fix <= 1.5 and calls_fix == 2
    assert t_old is not None and t_old >= 8.0 and calls_old > calls_fix


def test_no_valid_goal_does_not_back_off():
    n, g = nav(plan_period_s=1.0), flat()
    n.set_goal(0.0, (3.0, 0.0, 0.0))
    r = n.request(0.0, (0.0, 0.0), g)
    n.result(0.1, r, False, reason=core.NO_VALID_GOAL)
    assert n.back == 0.0 and n.reason == core.NO_VALID_GOAL


def test_valid_goal_target():
    assert core.valid_goal_target((3.9, -0.42), (3.29, -1.69), None) is None
    assert core.valid_goal_target((3.9, -0.42), (3.29, -1.69), (3.6, -0.9)) == (3.6, -0.9)


def replay_4etueu_goal16(goal_side_timer):
    """A recorded run, robot2, goal 16 (test/data/4eTueu_robot2_goal16.jsonl, from robot2_art_nav.jsonl): ART's answers
    replayed at their times (request at sim_s - call_s), the robot where the plans started (interpolated), the goal
    sent every 0.1 s. Returns (first UNREACHABLE time, the navigator)."""
    path = os.path.join(os.path.dirname(os.path.realpath(__file__)), 'data', '4eTueu_robot2_goal16.jsonl')
    rows = [json.loads(line) for line in open(path)]
    cfg = rows[0]['config']
    n = nav(**cfg)
    n.cfg.goal_side_timer = goal_side_timer
    goal = tuple(rows[1]['goal'])
    plans = [r for r in rows if r['event'] == 'plan']
    ts = np.array([r['sim_s'] for r in plans])
    xs, ys = np.array([r['start'][0] for r in plans]), np.array([r['start'][1] for r in plans])
    t, k = rows[1]['sim_s'], 0
    while t < 200.0:
        n.set_goal(t, goal)
        robot = (float(np.interp(t, ts, xs)), float(np.interp(t, ts, ys)))
        while k < len(plans) and plans[k]['sim_s'] <= t + 1e-9:
            r = plans[k]
            start, target = r['start'], r['target']
            cap = max(0.0, math.hypot(start[0] - goal[0], start[1] - goal[1]) - cfg['target_max_m'])
            back = r['short_of_goal_m']
            req = dict(t=r['sim_s'] - r['call_s'], goal_id=n.goal_id, goal=n.goal, target=tuple(target), back=back,
                       clipped=False, robot=(start[0], start[1]), timed_out=False,
                       refused=back if back > cap + 0.05 else 0.0)
            n.inflight = req
            n.result(r['sim_s'], req, r['ok'], [(start[0], start[1], 0.0), (target[0], target[1], 0.0)],
                     reason=r['reason'])
            k += 1
        n.watch(t, (robot[0], robot[1], 0.0))
        n.update(t)
        if n.state(t, robot)[0] == 'UNREACHABLE':
            return round(t, 1), n
        t = round(t + 0.1, 3)
    return None, n


def test_backoff_paths_do_not_restart_the_no_path_time_4etueu_goal16():
    """SKID_ART_GOAL_FIX (goal_side_timer). Off: the replay gives UNREACHABLE where the run did (185.7 s), because
    each back-off path restarted the no-path time (last at 168.7 s; that path expires 173.7 s, + no_solution_s 12).
    On: the time runs from the newest goal-side path (163.3 s, the target_max_m point) or progress (distance to the
    goal 1 m less than then: about 170.4 s), so UNREACHABLE no_solution_s after that."""
    t_old, _ = replay_4etueu_goal16(False)
    t_fix, n = replay_4etueu_goal16(True)
    assert t_old is not None and abs(t_old - 185.7) <= 0.5
    assert t_fix is not None and abs(t_fix - (n.goal_side_t + 12.0)) <= 0.2
    assert t_fix <= t_old - 3.0
    assert 163.0 <= n.goal_side_t <= 171.0


def test_goal_side_timer_off_by_default():
    assert core.Config().goal_side_timer is False


def test_forward_stuck_counts_the_way_walked_along_the_heading():
    """SKID_ANYMAL_NAV_FIX (Config.forward_stuck): a recorded run 70-83 s, the robot walked 3.3 m to and fro between
    short goals on either side, all within 1 m of where the count began, and was taken as stuck. Walking that
    gets on (each leg along the heading) is not stuck with the fix; slipping back before a bank still is."""
    def run(forward_stuck, legs):
        n, g = nav(stuck_s=10.0, stuck_move_m=1.0, forward_stuck=forward_stuck), flat()
        t, x, stuck = 0.0, 0.0, False
        for heading, speed in legs:                     # each leg 2 s; the goal 5 m along the heading
            for _ in range(20):
                goal = (x + 5.0 * math.cos(heading), 5.0 * math.sin(heading), 0.0)
                n.set_goal(t, goal)
                r = n.request(t, (x, 0.0), g)
                if r is not None:
                    n.result(t + 0.05, r, True, [(x, 0.0), goal[:2]])
                stuck = n.watch(t, (x, 0.0, heading)) or stuck
                t, x = t + 0.1, x + speed * math.cos(heading) * 0.1
        return stuck
    turns = [(0.0, 0.25), (math.pi, 0.25)] * 6           # 0.5 m out, 0.5 m back, 24 s, 6 m walked
    assert run(False, turns)                             # the rule before: stuck
    assert not run(True, turns)
    slips = [(0.0, 0.2), (0.0, -0.2)] * 6                # 0.4 m up, slipping 0.4 m back, facing the bank
    assert run(False, slips) and run(True, slips)


def test_look_band_stops_at_or_above_dir_diff_thre():
    """SKID_ANYMAL_NAV_FIX: the ANYmal's dirDiffThre is 0.25, the look stop 0.2."""
    assert core.look_band(0.35, 0.2, 0.25) == pytest.approx((0.4, 0.25))
    assert core.look_band(0.35, 0.2, 0.1) == (0.35, 0.2)           # wheeled robots: as before
    assert core.look_band(0.35, 0.2, None) == (0.35, 0.2)


# ------------------------------------------------------------------ SKID_ART_MAP_STALE (map_signature, MapStaleWatch)
def test_map_signature_counts_measured_cells_and_their_heights():
    z = np.full((10, 10), np.nan, np.float32)
    assert core.map_signature(z) == (0, 0.0)
    z[2, 3], z[4, 4] = 0.5, 1.25
    assert core.map_signature(z) == (2, 1.75)
    shifted = np.roll(z, 2, axis=0)                     # the window moved with the robot, nothing new measured
    assert core.map_signature(shifted) == core.map_signature(z)
    z[4, 4] = 1.27                                       # a new measurement of a known cell
    assert core.map_signature(z) != (2, 1.75)


def test_map_goes_stale_only_while_the_robot_moves_and_fresh_at_the_next_change():
    w = core.MapStaleWatch(stale_s=10.0, move_m=0.5, turn_rad=0.5)
    sig = (910, 12.3)
    assert w.update(0.0, sig, (0.0, 0.0, 0.0)) is None
    for t in range(1, 30):                               # standing still: the map may well not change
        assert w.update(float(t), sig, (0.01, 0.0, 0.0)) is None
    assert not w.stale
    assert w.update(30.0, sig, (0.6, 0.0, 0.0)) == 'stale'   # unchanged 30 s and walked 0.6 m since the change
    assert w.stale and w.update(31.0, sig, (0.8, 0.0, 0.0)) is None
    assert w.update(32.0, sig, (0.0, 0.0, 0.0)) is None and w.stale   # back where it was: still stale (latched)
    assert w.update(33.0, (911, 12.4), (0.0, 0.0, 0.0)) == 'fresh'
    assert not w.stale and w.unchanged_s(35.0) == 2.0


def test_map_goes_stale_after_a_turn_in_place_and_not_before_stale_s():
    w = core.MapStaleWatch(stale_s=10.0, move_m=0.5, turn_rad=0.5)
    sig = (100, 1.0)
    w.update(0.0, sig, (0.0, 0.0, 3.0))
    assert w.update(5.0, sig, (0.0, 0.0, -2.9)) is None      # turned 0.38 rad across +-pi: not yet
    assert w.update(6.0, sig, (0.0, 0.0, -2.6)) is None      # turned 0.68 rad, but unchanged only 6 s
    assert w.update(10.0, sig, (0.0, 0.0, -2.6)) == 'stale'
    assert core.MapStaleWatch().update(0.0, None, (0.0, 0.0, 0.0)) is None   # no map yet


@pytest.mark.parametrize('stale', [False, True])
def test_no_known_ground_is_reported_as_map_stale_with_a_stale_map(stale):
    n = nav()
    n.map_stale = stale
    g = core.Grid(np.full((100, 100), np.nan, np.float32), 0.2, 0.0, 0.0)
    n.set_goal(0.0, (5.0, 0.0, 0.0))
    assert n.request(0.0, (0.0, 0.0), g) is None
    assert n.calls == 0 and n.fails == 1 and n.rounds == 1
    assert n.reason == ('map_stale' if stale else 'no_known_ground')
    for t in (1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0, 9.0):
        n.set_goal(t, (5.0, 0.0, 0.0))                    # the waypoint comes again (goal_timeout_s)
        n.update(t)
        n.request(t, (0.0, 0.0), g)
    assert n.state(9.0, (0.0, 0.0)) == ('UNREACHABLE', 'map_stale' if stale else 'no_known_ground')
