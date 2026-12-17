"""Transforms and the merge animation of the server view (hexplore_rerun.frames, hexplore_rerun.tf_tree)."""
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'python'))
from hexplore_rerun import frames  # noqa: E402
from hexplore_rerun.tf_tree import TfTree  # noqa: E402


def yaw_pose(x, y, z, yaw):
    return (np.array([x, y, z], dtype=float), frames.quat_from_rpy(0.0, 0.0, yaw))


def close(a, b, tol=1e-9):
    d, r = frames.distance(a, b)
    return d < tol and r < 1e-6


def test_compose_inverse_and_apply():
    a = yaw_pose(1, 2, 3, 0.7)
    b = yaw_pose(-4, 0.5, 1, -1.2)
    assert close(frames.compose(a, frames.inverse(a)), frames.IDENTITY)
    ab = frames.compose(a, b)
    p = np.array([[0.3, -0.2, 1.0]])
    assert np.allclose(frames.apply(ab, p), frames.apply(a, frames.apply(b, p)))
    assert math.isclose(frames.yaw_of(ab[1]), 0.7 - 1.2)
    assert np.allclose(frames.rotation_matrix(a[1]) @ [1, 0, 0], [math.cos(0.7), math.sin(0.7), 0])


def test_slerp_ends_and_middle():
    q0, q1 = frames.quat_from_rpy(0, 0, 0.2), frames.quat_from_rpy(0, 0, 1.4)
    assert np.allclose(frames.slerp(q0, q1, 0), q0) and np.allclose(frames.slerp(q0, q1, 1), q1)
    assert math.isclose(frames.yaw_of(frames.slerp(q0, q1, 0.5)), 0.8)
    # the short way round across +-pi
    mid = frames.slerp(frames.quat_from_rpy(0, 0, 3.0), frames.quat_from_rpy(0, 0, -3.0), 0.5)
    assert abs(abs(frames.yaw_of(mid)) - math.pi) < 1e-9


def test_all_maps_start_at_the_view_origin():
    animator = frames.MergeAnimator(['robot1', 'robot2', 'robot3'], duration=1.5)
    for robot in animator.robots:
        assert close(animator.pose(robot, 10.0), frames.IDENTITY)
        assert not animator.aligned(robot, 10.0)


def test_joining_robot_moves_smoothly_and_anchor_stays():
    animator = frames.MergeAnimator(['robot1', 'robot2', 'robot3'], duration=2.0)
    target = yaw_pose(10.0, -4.0, 0.5, math.pi / 2)
    started = animator.update(100.0, 'robot1', {'robot1': frames.IDENTITY, 'robot2': target})
    assert started == ['robot2']
    # the anchor does not move; the view frame is the anchor's local frame
    assert close(animator.pose('robot1', 100.0), frames.IDENTITY)
    assert close(animator.pose('robot1', 101.0), frames.IDENTITY)
    # half-way in time = half-way in translation and rotation (smoothstep(0.5) = 0.5)
    mid = animator.pose('robot2', 101.0)
    assert np.allclose(mid[0], [5.0, -2.0, 0.25])
    assert math.isclose(frames.yaw_of(mid[1]), math.pi / 4)
    # eased: slower at the start than in the middle
    assert np.linalg.norm(animator.pose('robot2', 100.2)[0]) < 0.1 * np.linalg.norm(target[0])
    assert animator.moving('robot2', 101.0) and not animator.aligned('robot2', 101.0)
    assert close(animator.pose('robot2', 102.0), target) and close(animator.pose('robot2', 150.0), target)
    assert animator.aligned('robot2', 102.0) and animator.aligned('robot1', 102.0)
    assert not animator.aligned('robot3', 102.0)


def test_view_frame_kept_when_the_anchor_is_not_aligned_yet():
    animator = frames.MergeAnimator(['robot1', 'robot2', 'robot3'], duration=1.0)
    c_from_2 = yaw_pose(1, 1, 0, 0.3)
    c_from_3 = yaw_pose(-5, 2, 0, -0.4)
    animator.update(10.0, 'robot1', {'robot2': c_from_2, 'robot3': c_from_3})
    # robot2 (first aligned in name order) keeps its place, robot3 comes to it
    assert close(animator.pose('robot2', 20.0), frames.IDENTITY)
    expected = frames.compose(frames.inverse(c_from_2), c_from_3)
    assert close(animator.pose('robot3', 20.0), expected, 1e-9)


def test_small_corrections_do_not_restart_and_large_ones_do():
    animator = frames.MergeAnimator(['robot1', 'robot2'], duration=1.0)
    target = yaw_pose(3, 0, 0, 0)
    animator.update(0.0, 'robot1', {'robot1': frames.IDENTITY, 'robot2': target})
    assert animator.update(5.0, 'robot1', {'robot1': frames.IDENTITY, 'robot2': yaw_pose(3.01, 0, 0, 0)}) == []
    moved = yaw_pose(4, 0, 0, 0)
    assert animator.update(6.0, 'robot1', {'robot1': frames.IDENTITY, 'robot2': moved}) == ['robot2']
    # from where it is drawn to the new pose
    assert np.allclose(animator.pose('robot2', 6.5)[0], [3.5, 0, 0])


def test_dropped_robot_goes_back_to_the_origin():
    animator = frames.MergeAnimator(['robot1', 'robot2'], duration=1.0)
    animator.update(0.0, 'robot1', {'robot1': frames.IDENTITY, 'robot2': yaw_pose(3, 0, 0, 0)})
    assert animator.update(5.0, 'robot1', {'robot1': frames.IDENTITY}) == ['robot2']
    assert close(animator.pose('robot2', 6.0), frames.IDENTITY)
    assert not animator.aligned('robot2', 6.0)


def test_tf_tree_lookup_skips_blocked_frames():
    tree = TfTree(blocked={'r/map'})
    tree.set('r/base', 'r/base_link', yaw_pose(0, 0, 0.1, 0))
    tree.set('r/base_link', 'r/velodyne', yaw_pose(0.2, 0, 0.4, 0))
    tree.set('r/map', 'r/base_link', yaw_pose(50, 0, 0, 1.0))
    tree.set('r/map', 'r/velodyne', yaw_pose(-50, 0, 0, 0))
    velodyne_from_base = tree.lookup('r/velodyne', 'r/base')
    assert np.allclose(velodyne_from_base[0], [-0.2, 0, -0.5])
    assert tree.lookup('r/base', 'r/nowhere') is None
    assert close(tree.lookup('r/base', 'r/base'), frames.IDENTITY)


def test_chase_camera_looks_at_the_target_from_behind_and_above():
    eye, q = frames.chase_camera([10.0, 5.0, 1.0], math.pi / 2, 6.0, 8.0)
    assert np.allclose(eye, [10.0, -1.0, 9.0])
    r = frames.rotation_matrix(q)
    # z (forward) points at the target, x (right) is horizontal and to the right of the heading, y points down
    assert np.allclose(r[:, 2], np.array([0.0, 6.0, -8.0]) / 10.0)
    assert np.allclose(r[:, 0], [1.0, 0.0, 0.0])
    assert r[2, 1] < 0
    assert np.allclose(frames.rotation_matrix(frames.quat_from_matrix(r)), r)
    # looking 2 m ahead of the target: the same eye, a flatter view
    eye2, q2 = frames.chase_camera([10.0, 5.0, 1.0], math.pi / 2, 6.0, 8.0, ahead=2.0)
    assert np.allclose(eye2, eye)
    assert np.allclose(frames.rotation_matrix(q2)[:, 2], np.array([0.0, 8.0, -8.0]) / math.sqrt(128.0))


def test_follow_angle_takes_the_short_way():
    assert frames.follow_angle(None, 1.0, 0.1) == 1.0
    assert math.isclose(frames.follow_angle(0.0, 1.0, 0.5), 0.5)
    stepped = frames.follow_angle(3.0, -3.0, 0.5)
    assert stepped > 3.0   # across +-pi, not back through 0
