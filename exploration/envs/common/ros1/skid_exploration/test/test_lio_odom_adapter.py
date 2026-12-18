"""lio_odom_adapter.py (SKID_LIO_BACKEND=fastlio|kissicp|kissimu): gravity from the gated still IMU, body-frame twist
from consecutive poses, poses passed through unchanged, stamps snapped onto the exact scan stamp, bad input dropped. ROS-free part only (OdomAdapter);
the node itself: lio_odom_adapter.test.

    python3 -m pytest -p no:cacheprovider exploration/envs/common/ros1/skid_exploration/test/test_lio_odom_adapter.py
"""
import importlib.util
import os
import sys

import numpy as np
import pytest
from scipy.spatial.transform import Rotation as Rot

sys.dont_write_bytecode = True
_PATH = os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', 'scripts', 'lio_odom_adapter.py')
_spec = importlib.util.spec_from_file_location('lio_odom_adapter', _PATH)
lio = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(lio)

G = np.array([0.0, 0.0, -9.81])
NS = 1000000000


def ns(t):
    return int(round(t * NS))


def _ready(samples=200, gravity=G, noise=0.0, seed=0):
    a = lio.OdomAdapter(samples)
    rng = np.random.default_rng(seed)
    for _ in range(samples):
        a.add_imu(-gravity + noise * rng.standard_normal(3))
    return a


def test_gravity_is_minus_the_mean_specific_force_of_the_first_samples():
    tilted = Rot.from_euler('xy', [0.03, -0.02]).inv().apply(G)    # a slightly tilted start: gravity in camera_init
    a = lio.OdomAdapter(200)
    rng = np.random.default_rng(1)
    fixed = [a.add_imu(-tilted + 0.01 * rng.standard_normal(3)) for _ in range(200)]
    assert fixed == [False] * 199 + [True]
    np.testing.assert_allclose(a.gravity, tilted, atol=3e-3)
    # later samples (the robot moving) never refit it
    before = a.gravity.copy()
    assert a.add_imu([5.0, 5.0, 5.0]) is False
    np.testing.assert_array_equal(a.gravity, before)


def test_non_finite_imu_samples_are_not_counted():
    a = lio.OdomAdapter(3)
    assert a.add_imu([np.nan, 0, 9.81]) is False
    assert a.add_imu([0, np.inf, 9.81]) is False
    assert a.add_imu([0, 0, 9.81]) is False and a.add_imu([0, 0, 9.81]) is False
    assert a.add_imu([0, 0, 9.81]) is True
    np.testing.assert_allclose(a.gravity, G)


def test_odometry_before_gravity_is_held():
    a = lio.OdomAdapter(5)
    assert a.add_pose(ns(1.0), [0, 0, 0], [0, 0, 0, 1]) is None and a.reason == 'no_gravity'
    for _ in range(5):
        a.add_imu(-G)
    out = a.add_pose(ns(1.1), [0, 0, 0], [0, 0, 0, 1])
    assert out is not None
    np.testing.assert_allclose(out['gravity'], G)
    # the held message did not become the twist reference: the first published pose has zero twist
    np.testing.assert_array_equal(out['linear'], np.zeros(3))
    np.testing.assert_array_equal(out['angular'], np.zeros(3))


def test_pose_is_passed_through_unchanged():
    a = _ready()
    q = Rot.from_euler('zyx', [0.7, 0.1, -0.05]).as_quat()
    out = a.add_pose(ns(12.345), [1.0, -2.0, 0.5], q)
    np.testing.assert_array_equal(out['position'], [1.0, -2.0, 0.5])
    np.testing.assert_array_equal(out['quaternion'], q)


def test_twist_is_in_body_axes_from_consecutive_poses():
    a = _ready()
    yaw0, yaw1, dt = 0.5, 0.6, 0.1
    a.add_pose(ns(10.0), [0, 0, 0], Rot.from_euler('z', yaw0).as_quat())
    R1 = Rot.from_euler('z', yaw1)
    world_step = np.array([0.1, 0.05, -0.02])
    out = a.add_pose(ns(10.0 + dt), world_step, R1.as_quat())
    np.testing.assert_allclose(out['linear'], R1.inv().apply(world_step) / dt, atol=1e-12)
    np.testing.assert_allclose(out['angular'], [0, 0, (yaw1 - yaw0) / dt], atol=1e-9)


def test_twist_of_a_constant_body_velocity_circle():
    # a robot driving forward at 1 m/s while turning at 0.5 rad/s: body twist ~ (1, 0, 0) / (0, 0, 0.5)
    a = _ready()
    v, w, dt = 1.0, 0.5, 0.05
    for k in range(40):
        t = k * dt
        yaw = w * t
        P = [v / w * np.sin(yaw), v / w * (1 - np.cos(yaw)), 0.0]
        out = a.add_pose(ns(100.0 + t), P, Rot.from_euler('z', yaw).as_quat())
    np.testing.assert_allclose(np.linalg.norm(out['linear']), v * np.sinc(w * dt / 2 / np.pi), rtol=1e-6)
    np.testing.assert_allclose(out['angular'], [0, 0, w], atol=1e-9)


@pytest.mark.parametrize('stamp', [10.0, 9.9])
def test_repeated_or_regressed_stamps_are_dropped(stamp):
    a = _ready()
    assert a.add_pose(ns(10.0), [0, 0, 0], [0, 0, 0, 1]) is not None
    assert a.add_pose(ns(stamp), [1, 0, 0], [0, 0, 0, 1]) is None and a.reason == 'stamp_not_increasing'
    # the dropped pose is not the reference of the next twist
    out = a.add_pose(ns(10.1), [0.1, 0, 0], [0, 0, 0, 1])
    np.testing.assert_allclose(out['linear'], [1.0, 0, 0])


@pytest.mark.parametrize('position,quaternion', [
    ([np.nan, 0, 0], [0, 0, 0, 1]),
    ([0, 0, 0], [0, 0, 0, np.inf]),
    ([0, 0, 0], [0, 0, 0, 1.2]),      # not a unit quaternion
])
def test_non_finite_or_invalid_poses_are_dropped(position, quaternion):
    a = _ready()
    assert a.add_pose(ns(1.0), position, quaternion) is None and a.reason == 'non_finite'
    assert a.last is None


def test_gravity_output_is_a_copy():
    a = _ready()
    out = a.add_pose(ns(1.0), [0, 0, 0], [0, 0, 0, 1])
    out['gravity'][:] = 0
    np.testing.assert_allclose(a.gravity, G)


def test_stamp_without_scans_passes_unchanged():
    a = _ready()
    out = a.add_pose(123456789012, [0, 0, 0], [0, 0, 0, 1])
    assert out['stamp_ns'] == 123456789012 and a.unmatched == 1 and a.snapped == 0


def test_kiss_imu_float_round_trip_is_snapped_back_to_the_scan_stamp():
    # KISS-IMU publishes rospy.Time.from_sec(stamp.to_sec()): truncation leaves about half the 1 ms Gazebo stamps
    # 1 ns early. aerial_sensor_bridge pairs by the exact nanosecond, so the adapter restores the scan stamp.
    def from_sec(t):           # genpy.Time.from_sec
        secs = int(t)
        return secs * NS + int((t - secs) * NS)
    a = _ready()
    off = 0
    for k in range(1, 400):
        scan = 1234 * NS + k * 100 * 1000000 + 7 * 1000000       # 10 Hz, on the 1 ms physics grid
        a.add_scan_stamp(scan)
        backend = from_sec(scan / NS)
        off += backend != scan
        out = a.add_pose(backend, [0.01 * k, 0, 0], [0, 0, 0, 1])
        assert out is not None and out['stamp_ns'] == scan
    assert off > 0 and a.snapped == off and a.unmatched == 0
    np.testing.assert_allclose(out['linear'], [0.1, 0, 0], rtol=1e-9)


def test_snap_takes_the_nearest_scan_within_the_tolerance_only():
    a = _ready()
    for t in (10.0, 10.1, 10.2):
        a.add_scan_stamp(ns(t))
    assert a.add_pose(ns(10.1) + 400000, [0, 0, 0], [0, 0, 0, 1])['stamp_ns'] == ns(10.1)    # 0.4 ms: snapped
    assert a.add_pose(ns(10.2) + 2000000, [0, 0, 0], [0, 0, 0, 1])['stamp_ns'] == ns(10.2) + 2000000   # 2 ms: kept
    assert a.unmatched == 1


def test_scan_history_is_bounded():
    a = lio.OdomAdapter(1, scan_history=5)
    for k in range(100):
        a.add_scan_stamp(k)
    assert list(a.scans) == [95, 96, 97, 98, 99]
