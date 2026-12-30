"""Teammate masking of heha_robot_bridge (scripts/teammate_mask.py); no ROS needed.

    python3 -m pytest -p no:cacheprovider exploration/baselines/skid_heha/test/test_teammate_mask.py
"""
import math
import os
import sys

import numpy as np

sys.dont_write_bytecode = True
sys.path.insert(0, os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', 'scripts'))
import teammate_mask as tm  # noqa: E402

# Scout: 0.925 x 0.70 m, OS1 0.4877 m above the model origin, HEHA floor 0.74 m below the OS1.
SCOUT = tm.Body(0.925, 0.70, 0.0, 0.4877, 0.74)
# ANYmal C under tbai: 1.30 x 0.90 m, Avia 0.25 m ahead of and 0.45 m above the base, floor 1.00 m below it.
ANYMAL = tm.Body(1.30, 0.90, 0.25, 0.45, 1.00)
# Aerial drone: 0.60 x 0.60 m, sensor 0.20 m below the body, not a HEHA robot (floor unknown).
DRONE = tm.Body(0.60, 0.60, 0.0, -0.20, None)


def test_box_extents_of_a_scout():
    box = tm.box_of((10.0, 5.0, 0.74), 0.0, SCOUT)
    assert math.isclose(box.half_length, 0.4625 + 0.3) and math.isclose(box.half_width, 0.35 + 0.3)
    assert math.isclose(box.z_low, 0.1)                       # floor (0) + clearance
    assert math.isclose(box.z_high, 0.74 - 0.4877 + 1.0)      # base + 1 m
    assert (box.cx, box.cy) == (10.0, 5.0)


def test_points_inside_and_outside_the_box():
    box = tm.box_of((0.0, 0.0, 0.74), 0.0, SCOUT)
    points = np.array([[0.0, 0.0, 0.5],      # body
                       [0.70, 0.60, 1.2],    # corner of the box, under the top
                       [0.0, 0.0, 0.05],     # ground under the teammate: kept
                       [0.0, 0.0, 1.40],     # above base + 1 m: kept
                       [0.80, 0.0, 0.5],     # beyond length / 2 + margin: kept
                       [0.0, 0.70, 0.5]],    # beyond width / 2 + margin: kept
                      dtype=np.float32)
    assert tm.keep_outside(points, [box]).tolist() == [False, False, True, True, True, True]


def test_box_follows_heading_and_sensor_offset():
    # ANYmal heading +y: body centre 0.25 m behind the Avia, i.e. at y - 0.25; long axis along y.
    box = tm.box_of((2.0, 3.0, 1.0), math.pi / 2, ANYMAL)
    assert math.isclose(box.cx, 2.0, abs_tol=1e-9) and math.isclose(box.cy, 2.75)
    points = np.array([[2.0, 2.75 + 0.94, 0.5],   # along the long axis (half 0.65 + 0.3 = 0.95): masked
                       [2.0 + 0.94, 2.75, 0.5],   # across (half 0.45 + 0.3 = 0.75): kept
                       [2.0, 2.75, 0.05]],        # floor (sensor - 1.0) + 0.1 = 0.1: kept
                      dtype=np.float32)
    assert tm.keep_outside(points, [box]).tolist() == [False, True, True]


def test_unknown_floor_starts_below_the_base():
    box = tm.box_of((0.0, 0.0, 3.0), 0.0, DRONE)
    assert math.isclose(box.z_low, 3.2 - 0.5) and math.isclose(box.z_high, 4.2)
    points = np.array([[0.0, 0.0, 3.0], [0.0, 0.0, 0.0]], dtype=np.float32)
    assert tm.keep_outside(points, [box]).tolist() == [False, True]


def test_no_teammate_keeps_everything():
    points = np.random.default_rng(0).uniform(-5, 5, (100, 3)).astype(np.float32)
    assert tm.keep_outside(points, []).all()
    assert tm.keep_outside(np.zeros((0, 3), np.float32), [tm.box_of((0, 0, 0.74), 0.0, SCOUT)]).shape == (0,)


def test_several_teammates():
    boxes = [tm.box_of((0.0, 0.0, 0.74), 0.0, SCOUT), tm.box_of((5.0, 0.0, 1.0), 0.0, ANYMAL)]
    points = np.array([[0.0, 0.0, 0.5], [4.75, 0.0, 0.5], [2.5, 0.0, 0.5]], dtype=np.float32)
    assert tm.keep_outside(points, boxes).tolist() == [False, False, True]


def test_teammate_frame_to_team_frame():
    # The teammate's own map is the team frame turned by 90 degrees and moved by (10, 0, 0.5).
    yaw = math.pi / 2
    R = np.array([[math.cos(yaw), -math.sin(yaw), 0], [math.sin(yaw), math.cos(yaw), 0], [0, 0, 1]])
    t = np.array([10.0, 0.0, 0.5])
    xyz, heading = tm.in_frame((np.array([1.0, 0.0, 0.74]), 0.0), R, t)
    assert np.allclose(xyz, [10.0, 1.0, 1.24]) and math.isclose(heading, yaw)
    box = tm.box_of(xyz, heading, SCOUT)
    team_points = np.array([[10.0, 1.0, 1.0], [11.0, 0.0, 1.0]], dtype=np.float32)
    assert tm.keep_outside(team_points, [box]).tolist() == [False, True]


def test_pose_history_nearest_sample():
    h = tm.PoseHistory(min_dt=0.1)
    assert h.nearest(1.0, 0.5) is None                        # no pose: nothing to mask
    for i in range(10):
        h.add(i * 0.25, (i * 0.25, 0.0, 0.0), 0.0)
        h.add(i * 0.25 + 0.05, (99.0, 0.0, 0.0), 0.0)        # within min_dt of the previous sample: not kept
    assert len(h.times) == 10
    xyz, _ = h.nearest(1.10, 0.5)
    assert math.isclose(xyz[0], 1.0)
    xyz, _ = h.nearest(1.15, 0.5)
    assert math.isclose(xyz[0], 1.25)
    xyz, _ = h.nearest(-0.3, 0.5)
    assert math.isclose(xyz[0], 0.0)
    assert h.nearest(10.0, 0.5) is None                       # too far from every sample
    h.add(0.0, (7.0, 0.0, 0.0), 0.0)                          # clock reset: history starts again
    assert h.times == [0.0] and math.isclose(h.nearest(0.0, 0.5)[0][0], 7.0)
