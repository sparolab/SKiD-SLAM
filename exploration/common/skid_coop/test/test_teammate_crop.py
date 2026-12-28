"""Teammate crop (skid_coop.teammate_crop) on a synthetic cloud."""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'python'))
from skid_coop import teammate_crop as T  # noqa: E402


def cloud():
    """An ANYmal-sized body at (5, 0) (LiDAR 0.88 m up), its floor, a wall 3 m away, a far drone body at (0, 8, 3)."""
    rng = np.random.default_rng(0)
    body = np.c_[rng.uniform(4.5, 5.5, 200), rng.uniform(-0.4, 0.4, 200), rng.uniform(0.2, 0.95, 200)]
    floor = np.c_[rng.uniform(4, 6, 100), rng.uniform(-1, 1, 100), np.zeros(100)]
    wall = np.c_[np.full(100, 8.0), rng.uniform(-2, 2, 100), rng.uniform(0, 2, 100)]
    drone = np.c_[rng.uniform(-0.3, 0.3, 50), rng.uniform(7.7, 8.3, 50), rng.uniform(2.9, 3.1, 50)]
    return body, floor, wall, drone


def crop():
    return T.Crop({'robot2': 'anymal_c', 'robot3': 'drone'})


def test_points_in_the_mate_body_are_removed_and_others_kept():
    body, floor, wall, drone = cloud()
    c = crop()
    c.on_mate('robot2', (5.0, 0.0, 0.88), 0.0, 100.0)
    c.on_mate('robot3', (0.0, 8.0, 3.0), 0.0, 100.0)
    pts = np.vstack([body, floor, wall, drone])
    keep, removed = c.keep(pts, 100.5)
    assert not keep[:200].any(), 'ANYmal body removed'
    assert keep[200:300].all(), 'its floor kept'
    assert keep[300:400].all(), 'the wall kept'
    assert not keep[400:].any(), 'drone body removed'
    assert removed == {'robot2': 200, 'robot3': 50}


def test_whole_body_takes_the_feet_that_the_voxel_crop_keeps():
    """Mine: the ANYmal's LiDAR is 1.01 m above the floor when it walks, 0.88 in BODIES: 23 cm stay."""
    rng = np.random.default_rng(1)
    feet = np.c_[rng.uniform(4.6, 5.4, 100), rng.uniform(-0.3, 0.3, 100), rng.uniform(0.03, 0.22, 100)]
    _, _, wall, _ = cloud()
    pts = np.vstack([feet, wall])
    for whole, kept in ((False, 100), (True, 0)):
        c = T.Crop({'robot2': 'anymal_c'}, whole=whole)
        c.on_mate('robot2', (5.0, 0.0, 1.01), 0.0, 100.0)
        keep, _ = c.keep(pts, 100.0)
        assert keep[:100].sum() == kept
        assert keep[100:].all(), 'the wall is kept'
    assert T.volume('drone', (0, 0, 3), 0, 0, True) == T.volume('drone', (0, 0, 3), 0, 0), 'a drone is whole already'


def test_no_mate_pose_changes_nothing():
    pts = np.vstack(cloud())
    keep, removed = crop().keep(pts, 100.0)
    assert keep.all() and removed == {}


def test_a_stale_pose_changes_nothing():
    pts = np.vstack(cloud())
    c = crop()
    c.on_mate('robot2', (5.0, 0.0, 0.88), 0.0, 100.0)
    keep, removed = c.keep(pts, 100.0 + T.DEFAULT_MAX_AGE_S + 0.1)
    assert keep.all() and removed == {}
    keep, _ = c.keep(pts, 100.0 + T.DEFAULT_MAX_AGE_S - 0.1)
    assert not keep.all(), 'within max_age_s it crops'


def test_moving_mate_volume_grows_with_age():
    a = T.volume('scout', (0, 0, 0.75), 1.0, 0.0)
    b = T.volume('scout', (0, 0, 0.75), 1.0, 2.0)
    assert abs(b[2] - a[2] - 2.0) < 1e-9


def test_own_box_flags_points_at_the_own_start():
    pts = np.array([[0.3, 0.3, 0.6], [2.0, 0.0, 0.6]])
    m = T.in_own_box(pts, 'anymal_c', (0.0, 0.0, 0.88))
    assert m.tolist() == [True, False]
