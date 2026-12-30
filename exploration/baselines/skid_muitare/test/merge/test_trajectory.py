import math

import numpy as np
import pytest

from skid_muitare.merge.trajectory import (PathFollower, astar, greedy_closest, invert, nearest_index, path_to_overlap,
                                polyline_length, trajectory_graph, transform_points)


def pose(x, y, yaw):
    T = np.eye(4)
    T[:2, :2] = [[math.cos(yaw), -math.sin(yaw)], [math.sin(yaw), math.cos(yaw)]]
    T[:2, 3] = [x, y]
    return T


def line(n, step=1.0):
    return np.array([[i * step, 0.0, 0.0] for i in range(n)])


def test_transform_and_inverse_round_trip():
    T = pose(3.0, -2.0, 0.7)
    points = np.random.RandomState(0).rand(10, 3)
    assert np.allclose(transform_points(invert(T), transform_points(T, points)), points)
    assert np.allclose(transform_points(T, [[1.0, 0.0, 0.0]]), [[3.0 + math.cos(0.7), -2.0 + math.sin(0.7), 0.0]])


def test_polyline_length():
    assert polyline_length(line(5)) == pytest.approx(4.0)
    assert polyline_length(line(1)) == 0.0


def test_graph_connects_consecutive_key_poses_only_without_a_link_radius():
    graph = trajectory_graph(line(4), 0.0)
    assert [sorted(n for n, _ in edges) for edges in graph] == [[1], [0, 2], [1, 3], [2]]


def test_astar_follows_the_trajectory_backwards():
    path, length = astar(line(10), 9, [2, 3], 0.0)
    assert path == [9, 8, 7, 6, 5, 4, 3]
    assert length == pytest.approx(6.0)


def test_astar_takes_the_shortcut_where_the_trajectory_passes_the_same_place():
    # Out along y = 0, then back along y = 1: the end is 1 m from the start.
    out = [[x, 0.0, 0.0] for x in range(0, 11)]
    back = [[x, 1.0, 0.0] for x in range(10, -1, -1)]
    points = np.array(out + back)
    along, long_way = astar(points, len(points) - 1, [0], 0.0)
    assert long_way == pytest.approx(21.0)
    assert along == list(range(len(points) - 1, -1, -1))
    short, length = astar(points, len(points) - 1, [0], 1.2)
    assert short == [len(points) - 1, 0]
    assert length == pytest.approx(1.0)


def test_astar_goes_to_the_cheapest_goal():
    path, length = astar(line(10), 5, [0, 8], 0.0)
    assert path == [5, 6, 7, 8] and length == pytest.approx(3.0)


def test_astar_without_goal_or_start():
    assert astar(line(5), 2, [], 0.0) == ([], math.inf)
    assert astar(line(5), 7, [1], 0.0) == ([], math.inf)
    assert astar(np.empty((0, 3)), 0, [0], 0.0) == ([], math.inf)


def test_path_to_overlap_starts_at_the_nearest_key_pose():
    points = line(20)
    path, length = path_to_overlap(points, [18.2, 0.5, 0.0], [4, 5, 6], 0.0)
    assert path[0] == 18 and path[-1] == 6
    assert length == pytest.approx(12.0 + math.hypot(0.2, 0.5))
    assert path_to_overlap(points, [0, 0, 0], [], 0.0) == ([], math.inf)
    assert nearest_index(np.empty((0, 3)), [0, 0, 0]) == -1


def test_greedy_visit_takes_the_closest_frame_viewpoint_first():
    targets = np.array([[5.0, 0, 0], [1.0, 0, 0], [3.0, 0, 0], [9.0, 0, 0]])
    assert greedy_closest([0, 0, 0], targets, 100) == [1, 2, 0, 3]
    assert greedy_closest([0, 0, 0], targets, 2) == [1, 2]
    assert greedy_closest([4.2, 0, 0], targets, 3) == [0, 2, 1]        # each one from the one before it
    assert greedy_closest([0, 0, 0], targets, 0) == []
    assert greedy_closest([0, 0, 0], np.empty((0, 3)), 5) == []


def test_path_follower_hands_out_points_within_the_lookahead_and_finishes():
    follower = PathFollower(line(6, 2.0), reach_radius=0.5, lookahead=3.0)
    assert np.allclose(follower.waypoint([0.0, 0.0, 0.0]), [2.0, 0, 0])      # 0 is reached, 2 within 3 m
    assert np.allclose(follower.waypoint([1.0, 0.0, 0.0]), [4.0, 0, 0])
    assert np.allclose(follower.waypoint([3.8, 0.0, 0.0]), [6.0, 0, 0])
    position = np.array([3.8, 0.0, 0.0])
    for _ in range(200):
        target = follower.waypoint(position)
        if target is None:
            break
        position = position + 0.2 * (target - position) / max(np.linalg.norm(target - position), 1e-9)
    assert follower.done and follower.waypoint(position) is None
    assert position[0] == pytest.approx(10.0, abs=0.6)


def test_path_follower_always_gives_the_next_point_even_beyond_the_lookahead():
    follower = PathFollower([[50.0, 0, 0]], reach_radius=1.0, lookahead=3.0)
    assert np.allclose(follower.waypoint([0, 0, 0]), [50.0, 0, 0])
    assert follower.waypoint([49.5, 0, 0]) is None
