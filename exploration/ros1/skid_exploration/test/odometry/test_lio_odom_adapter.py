"""lio_odom_adapter.py (SKID_LIO_BACKEND=fastlio|kissicp|kissimu): gravity from the gated still IMU, body-frame twist
from consecutive poses, poses passed through unchanged, stamps snapped onto the exact scan stamp, bad input dropped; and
the re-level (relevel_tau_s > 0, SKID_R2_RELEVEL=on; class Relevel): a constant tilt of the backend's world removed, a
pure yaw untouched, walking-like acceleration, the start. ROS-free part only (OdomAdapter);
the node itself: lio_odom_adapter.test, lio_odom_adapter_relevel.test.

    python3 -m pytest -p no:cacheprovider exploration/ros1/skid_exploration/test/odometry/test_lio_odom_adapter.py
"""
import sys

import numpy as np
import pytest
from scipy.spatial.transform import Rotation as Rot

sys.dont_write_bytecode = True
from skid_exploration import lio_odom_adapter as lio  # noqa: E402  (conftest.py puts the module on the path)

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


# ---------------------------------------------------------------------------------------------------------------
# Re-level (relevel_tau_s > 0). A synthetic robot: true body rotation R_true(t) and position, an IMU at 200 Hz that
# measures f = R_true^T (a_world - g_world), and a backend whose world is the true one rotated by a fixed tilt E:
# R_backend = E R_true, p_backend = E p_true. camera_init = the body frame at rest (identity), so gravity = G.
IMU_HZ, SCAN_HZ = 200, 10
LEVEL = Rot.from_quat([0.0, 0.0, 0.0, 1.0])     # (scipy 1.3 of Noetic has no Rotation.identity / magnitude)


def tilt_deg(R_est, R_true):
    """Angle between the body-frame up vectors: the roll / pitch error, whatever the yaw."""
    up = np.array([0.0, 0.0, 1.0])
    return np.degrees(np.arccos(np.clip(np.dot(R_est.inv().apply(up), R_true.inv().apply(up)), -1.0, 1.0)))


def yaw_of(R):
    x = R.apply([1.0, 0.0, 0.0])
    return np.arctan2(x[1], x[0])


def simulate(seconds, world_tilt=LEVEL, tau=20.0, yaw_rate=0.0, body_pitch=0.0, stride_acc=0.0, noise=0.0,
             speed=0.0, still_s=1.0, seed=0, backend_at=None):
    """Runs OdomAdapter with the re-level on a consistent motion (the IMU's acceleration is the derivative of the
    velocity the position is integrated from). Returns the adapter and a list of rows (t, out, R_true, p_true,
    R_backend, p_backend, correction_deg). After still_s the robot reaches `speed` within 2 s and turns at yaw_rate;
    stride_acc: amplitude (m/s^2) of a 2.5 Hz forward and a 5 Hz vertical acceleration (zero mean, as a trot);
    noise: white accelerometer noise (m/s^2) while moving (the gate's standstill is quiet). backend_at(t): the backend's world tilt at time t after the start
    (default: the constant world_tilt)."""
    rng = np.random.default_rng(seed)
    a = lio.OdomAdapter(200, relevel_tau_s=tau)
    rows = []
    start = 100.0
    omega = 2 * np.pi * 2.5

    def velocity(moving):
        if moving <= 0:
            return np.zeros(3)
        forward = speed * min(moving / 2.0, 1.0) + stride_acc / omega * np.sin(omega * moving)
        up = 0.5 * stride_acc / (2 * omega) * np.sin(2 * omega * moving)
        return Rot.from_euler('z', yaw_rate * moving).apply([forward, 0.0, up])

    position = np.zeros(3)
    h = 1e-4
    for k in range(int(round((still_s + seconds) * IMU_HZ)) + 1):
        t = k / IMU_HZ
        moving = max(t - still_s, 0.0)
        R_true = Rot.from_euler('zy', [yaw_rate * moving, body_pitch if moving > 0 else 0.0])
        acc_world = (velocity(moving + h) - velocity(moving - h)) / (2 * h) if moving > h else np.zeros(3)
        position = position + velocity(moving - 0.5 / IMU_HZ) / IMU_HZ
        force = R_true.inv().apply(acc_world - G) + (noise * rng.standard_normal(3) if moving > 0 else 0.0)
        a.add_imu(force, ns(start + t))
        if k % (IMU_HZ // SCAN_HZ) == 0 and t >= 1.0:           # the backend starts once gravity is fixed (1 s)
            E = world_tilt if backend_at is None else backend_at(moving)
            R_backend, p_backend = E * R_true, E.apply(position)
            out = a.add_pose(ns(start + t), p_backend, R_backend.as_quat())
            assert out is not None
            rows.append((t, out, R_true, position.copy(), R_backend, p_backend, a.relevel.status()['correction_deg']))
    return a, rows


def test_relevel_off_is_the_default_and_passes_the_pose():
    assert lio.OdomAdapter().relevel is None and lio.OdomAdapter(relevel_tau_s=0.0).relevel is None
    a = _ready()
    a.add_imu([3.0, 0.0, 9.0], ns(5.0))            # a stamped sample after gravity: ignored when off
    q = Rot.from_euler('zyx', [0.7, 0.1, -0.05]).as_quat()
    out = a.add_pose(ns(12.345), [1.0, -2.0, 0.5], q)
    np.testing.assert_array_equal(out['position'], [1.0, -2.0, 0.5])
    np.testing.assert_array_equal(out['quaternion'], q)


@pytest.mark.parametrize('tau', [-1.0, float('nan'), float('inf')])
def test_relevel_refuses_a_bad_time_constant(tau):
    with pytest.raises(ValueError):
        lio.OdomAdapter(relevel_tau_s=tau)


def test_relevel_removes_a_constant_tilt_of_the_backend_world():
    E = Rot.from_euler('xy', np.radians([0.8, -0.6]))                  # 1.0 deg in all
    _, rows = simulate(60.0, world_tilt=E, speed=0.3)
    before = [tilt_deg(r[4], r[2]) for r in rows]
    after = [tilt_deg(Rot.from_quat(r[1]['quaternion']), r[2]) for r in rows]
    assert min(before) > 0.99
    # after the blend-in what is left is the speed change inside the window: 0.3 m/s / (20 s * g) = 0.09 deg, gone
    # once the start has left the average
    assert max(x for r, x in zip(rows, after) if r[0] > 21.0) < 0.10
    assert max(x for r, x in zip(rows, after) if r[0] > 55.0) < 0.02
    # the gravity vector is the one of the standstill, unchanged
    np.testing.assert_allclose(rows[-1][1]['gravity'], G, atol=1e-9)


def test_relevel_position_follows_the_true_path_once_levelled():
    E = Rot.from_euler('y', np.radians(1.0))                           # the backend's path climbs 1.7 cm per metre
    _, rows = simulate(120.0, world_tilt=E, speed=0.3)
    late = [r for r in rows if r[0] > 25.0]
    step_true = late[-1][3] - late[0][3]
    step_backend = late[-1][5] - late[0][5]
    step_out = late[-1][1]['position'] - late[0][1]['position']
    assert abs(step_backend[2]) > 0.4                                   # 28.5 m * sin(1 deg) = 0.50 m of false height
    np.testing.assert_allclose(step_out, step_true, atol=1e-2)          # 0.02 deg left of the start's speed change


def test_relevel_is_tilt_only_body_frame_steps_and_yaw_are_the_backends():
    E = Rot.from_euler('xy', np.radians([0.8, -0.6]))
    _, rows = simulate(60.0, world_tilt=E, yaw_rate=0.3, speed=0.3, body_pitch=np.radians(5.0), stride_acc=2.0)
    for (t0, o0, _, _, R0, p0, _), (t1, o1, _, _, R1, p1, _) in zip(rows[:-1], rows[1:]):
        # the step seen from the body is exactly the backend's: R_out^T dp_out = R_backend^T dp
        np.testing.assert_allclose(Rot.from_quat(o1['quaternion']).inv().apply(o1['position'] - o0['position']),
                                   R1.inv().apply(p1 - p0), atol=1e-12)
        # so the body-frame linear twist is the one the adapter publishes without the re-level
        np.testing.assert_allclose(o1['linear'], R1.inv().apply(p1 - p0) / (t1 - t0), atol=1e-9)
    # yaw: the correction has no component about "up"; with the body pitched 5 deg a 1 deg tilt moves the heading of
    # the body's x axis by about tan(5 deg) * 1 deg = 0.09 deg
    for r in rows:
        d = yaw_of(Rot.from_quat(r[1]['quaternion'])) - yaw_of(r[2])
        assert abs(np.degrees(np.arctan2(np.sin(d), np.cos(d)))) < 0.12


def test_relevel_leaves_a_pure_yaw_untouched():
    # a level backend that is right, turning fast on the spot: nothing to correct, nothing changed
    _, rows = simulate(40.0, yaw_rate=1.0)
    for r in rows:
        assert r[6] < 1e-9, r[6]
        np.testing.assert_allclose(r[1]['position'], r[5], atol=1e-12)
        got, want = r[1]['quaternion'], r[4].as_quat()
        np.testing.assert_allclose(got * np.sign(got @ want), want, atol=1e-12)
    np.testing.assert_allclose(rows[-1][1]['angular'], [0, 0, 1.0], atol=1e-9)


def test_relevel_with_walking_like_acceleration_and_noise():
    # a trot straight ahead: 3 m/s^2 at 2.5 Hz (zero mean), white accelerometer noise, a 1 deg tilt to remove
    E = Rot.from_euler('xy', np.radians([0.8, -0.6]))
    _, rows = simulate(120.0, world_tilt=E, speed=0.3, stride_acc=3.0, noise=0.5)
    after = np.array([tilt_deg(Rot.from_quat(r[1]['quaternion']), r[2]) for r in rows if r[0] > 60.0])
    # the stride's own speed swing, 0.19 m/s / (20 s g) = 0.06 deg, plus the noise
    assert after.mean() < 0.06 and after.max() < 0.12, (after.mean(), after.max())
    # and with nothing to remove the trot itself adds no more than that
    _, rows = simulate(120.0, speed=0.3, stride_acc=3.0, noise=0.5, seed=3)
    assert max(r[6] for r in rows if r[0] > 60.0) < 0.12


def test_relevel_limit_a_mean_acceleration_reads_as_tilt():
    # the stated limit. Walking a circle has a centripetal acceleration v w that turns with the heading; averaged over
    # tau it reads as a tilt of v w / (g sqrt(1 + (w tau)^2)): 0.3 m/s at 0.2 rad/s -> 0.085 deg, and never more than
    # v / (g tau) = 0.09 deg at any yaw rate. A right backend is made worse by that much and no more. A turn on the
    # spot (v = 0) costs nothing: test_relevel_leaves_a_pure_yaw_untouched
    _, rows = simulate(120.0, yaw_rate=0.2, speed=0.3)
    worst = max(tilt_deg(Rot.from_quat(r[1]['quaternion']), r[2]) for r in rows)
    late = [tilt_deg(Rot.from_quat(r[1]['quaternion']), r[2]) for r in rows if r[0] > 60.0]
    assert 0.07 < min(late) and max(late) < 0.09, (min(late), max(late))
    assert worst < 0.14, worst                     # 0.13 deg while the first window fills (half a circle in it)
    # a quarter turn while walking (5 s at 0.3 rad/s) and straight on: at most 0.3 m/s * sqrt(2) / (20 s g) = 0.12 deg
    a = lio.OdomAdapter(200, relevel_tau_s=20.0)
    rows = []
    position, yaw = np.zeros(3), 0.0
    for k in range(200 * 80 + 1):
        t = k / IMU_HZ
        rate = 0.3 if 40.0 <= t < 40.0 + np.pi / 2 / 0.3 else 0.0
        speed = 0.3 if t >= 1.0 else 0.0
        R_true = Rot.from_euler('z', yaw)
        acc_world = R_true.apply([0.0, speed * rate, 0.0])                # centripetal
        a.add_imu(R_true.inv().apply(acc_world - G), ns(100.0 + t))
        if k % 20 == 0 and t >= 1.0:
            out = a.add_pose(ns(100.0 + t), position, R_true.as_quat())
            rows.append((t, tilt_deg(Rot.from_quat(out['quaternion']), R_true)))
        position = position + R_true.apply([speed, 0.0, 0.0]) / IMU_HZ
        yaw += rate / IMU_HZ
    after_turn = [x for t, x in rows if t >= 40.0]
    assert 0.08 < max(after_turn) < 0.13, max(after_turn)
    assert max(x for t, x in rows if t > 78.0) < 0.03                    # and it decays with tau


def test_relevel_follows_a_backend_world_that_tilts_slowly():
    # FAST-LIO's world tilts in the first minutes of walking: 0.85 deg over 100 s here
    def drifting(moving):
        return Rot.from_euler('y', np.radians(0.85 * min(moving / 100.0, 1.0)))
    _, rows = simulate(200.0, backend_at=drifting, speed=0.3, stride_acc=3.0, noise=0.3)
    during = [tilt_deg(Rot.from_quat(r[1]['quaternion']), r[2]) for r in rows if 21.0 < r[0] < 101.0]
    after = [tilt_deg(Rot.from_quat(r[1]['quaternion']), r[2]) for r in rows if r[0] > 181.0]
    assert max(during) < 0.30, max(during)     # lag of a ramp: rate * tau = 0.0085 deg/s * 20 s = 0.17 deg
    assert max(after) < 0.12, max(after)
    assert tilt_deg(rows[-1][4], rows[-1][2]) > 0.84                    # the backend itself stays 0.85 deg off


def test_relevel_start_has_no_jump_and_the_first_pose_is_the_backends():
    # a start that is already 10 deg off (a robot that never stood still) and walks at once: the correction starts
    # at identity and grows without a step; it is complete after tau
    E = Rot.from_euler('xy', np.radians([6.0, 8.0]))
    _, rows = simulate(60.0, world_tilt=E, speed=0.3, stride_acc=3.0, noise=0.5, still_s=1.0)
    first = rows[0]
    np.testing.assert_allclose(first[1]['position'], first[5], atol=1e-12)
    assert tilt_deg(Rot.from_quat(first[1]['quaternion']), first[4]) < 0.1
    correction = np.array([r[6] for r in rows])
    steps = np.abs(np.diff(correction))
    assert steps.max() < 0.12, steps.max()                 # 10 deg over 20 s = 0.05 deg per pose, plus the trot
    at = {round(r[0], 1): r[6] for r in rows}
    assert at[1.0] < 0.1 and 4.0 < at[11.0] < 6.0 and 9.8 < at[21.0] < 10.2
    late = [tilt_deg(Rot.from_quat(r[1]['quaternion']), r[2]) for r in rows if r[0] > 21.5]
    assert max(late) < 0.20, max(late)                     # the stride's speed swing and the noise, as above
    # consecutive output poses never turn more than the backend's own step plus that growth
    for (_, o0, *_), (_, o1, *_) in zip(rows[:-1], rows[1:]):
        turn = np.linalg.norm((Rot.from_quat(o0['quaternion']).inv() * Rot.from_quat(o1['quaternion'])).as_rotvec())
        assert np.degrees(turn) < 0.15


def test_relevel_at_rest_does_nothing_to_a_right_backend_and_keeps_the_odometry_contract():
    a, rows = simulate(30.0)
    assert max(r[6] for r in rows) < 1e-9
    status = a.relevel.status()
    assert status['weight'] == 1.0 and status['tau_s'] == 20.0 and status['held'] == 0 and status['imu_late'] == 0
    assert status['poses'] == len(rows) and abs(status['mean_force_mps2'] - 9.81) < 1e-9
    assert abs(status['window_s'] - 30.0) < 0.2
    # held before gravity, dropped on a repeated stamp, as without the re-level; a dropped pose is not integrated
    b = lio.OdomAdapter(5, relevel_tau_s=20.0)
    assert b.add_pose(ns(1.0), [0, 0, 0], [0, 0, 0, 1]) is None and b.reason == 'no_gravity'
    for k in range(5):
        b.add_imu(-G, ns(1.0 + 0.005 * k))
    assert b.add_pose(ns(1.1), [0, 0, 0], [0, 0, 0, 1]) is not None
    assert b.add_pose(ns(1.1), [5, 0, 0], [0, 0, 0, 1]) is None and b.reason == 'stamp_not_increasing'
    out = b.add_pose(ns(1.2), [0.1, 0, 0], [0, 0, 0, 1])
    np.testing.assert_allclose(out['position'], [0.1, 0, 0], atol=1e-12)
    np.testing.assert_allclose(out['linear'], [1.0, 0, 0], atol=1e-9)
    assert b.relevel.poses == 2


def test_relevel_bad_or_missing_imu_keeps_the_last_correction():
    a = lio.OdomAdapter(5, relevel_tau_s=2.0)
    for k in range(5):
        a.add_imu(-G, ns(1.0 + 0.005 * k))
    a.add_imu([np.nan, 0, 9.81], ns(1.03))                 # not finite: not used
    a.add_imu(-G, ns(1.02))                                # a stamp that went back: not used
    out = a.add_pose(ns(1.1), [0, 0, 0], [0, 0, 0, 1])
    assert out is not None and a.relevel.used == 5
    # no IMU at all for a while: poses still come out, with the correction held
    for k in range(1, 20):
        assert a.add_pose(ns(1.1 + 0.1 * k), [0.01 * k, 0, 0], [0, 0, 0, 1]) is not None
    assert a.relevel.used == 5 and a.relevel.status()['correction_deg'] < 1e-9
    # free fall (no direction in the mean force): the correction is held, not computed from noise
    b = lio.OdomAdapter(5, relevel_tau_s=0.05)
    for k in range(5):
        b.add_imu(-G, ns(1.0 + 0.005 * k))
    b.add_pose(ns(1.1), [0, 0, 0], [0, 0, 0, 1])
    for k in range(1, 200):
        b.add_imu([0.3, 0.0, 0.0], ns(1.1 + 0.005 * k))
    b.add_pose(ns(2.2), [0, 0, 0], [0, 0, 0, 1])
    assert b.relevel.held == 1 and b.relevel.status()['correction_deg'] < 1e-9


def test_force_log_shows_the_tilt_error():
    import json
    true, est = Rot.from_euler('xyz', [10, -4, 70], degrees=True), Rot.from_euler('xyz', [10, -4, 70], degrees=True)
    est = Rot.from_euler('x', 13, degrees=True) * est     # the odometry's world is tilted by 13 deg
    log = lio.ForceLog()
    for k in range(20):
        log.add(true.inv().apply(-G) + (0.01 if k % 2 else -0.01))
    row = json.loads(log.line(ns(5.1), est.as_quat()))
    up = Rot.from_quat(row['q']).apply(row['f'])
    assert row['n'] == 20 and abs(row['t'] - 5.1) < 1e-9
    assert abs(np.degrees(np.arccos(up[2] / np.linalg.norm(up))) - 13) < 0.01
    assert json.loads(log.line(ns(5.2), est.as_quat()))['n'] == 0     # each sample once


def test_tilt_line_reports_once_and_when_it_is_back():
    line, said = lio.TiltLine(), []
    for k in range(200):                                    # 20 s at 10 Hz, turning; 8 deg of wrong roll from 5 s to 12 s
        true = Rot.from_euler('zyx', [5 * k, 3, 2], degrees=True)
        est = Rot.from_euler('x', 8 if 50 <= k < 120 else 0, degrees=True) * true
        r = line.add(ns(0.1 * k), true.inv().apply(-G), 20, est.as_quat(), G)
        said += [(r[0], 0.1 * k)] if r else []
    assert [s[0] for s in said] == ['over', 'back'] and line.count == 1, said
    assert 5.0 < said[0][1] < 7.1 and 12.0 < said[1][1] < 14.1, said
    assert abs(line.largest - 8) < 0.05


def test_tilt_line_is_quiet_without_a_full_window_and_for_a_stride():
    line = lio.TiltLine()
    q = Rot.from_euler('x', 20, degrees=True).as_quat()
    assert all(line.add(ns(0.1 * k), -G, 20, q, G) is None for k in range(18))      # under 1.8 s: nothing said yet
    assert line.add(ns(1.9), -G, 0, q, G) is not None
    assert line.add(ns(60.0), -G, 0, q, G) is None                                  # no IMU since: no window
    line = lio.TiltLine()
    for k in range(300):                                                            # 3 m/s^2 to and fro at 2.5 Hz
        f = -G + np.array([3.0 * np.sin(2 * np.pi * 2.5 * 0.1 * k + 0.3), 0, 0])
        assert line.add(ns(0.1 * k), f, 20, [0, 0, 0, 1], G) is None
    assert line.largest < 1.0


def test_force_log_keeps_the_mean_of_its_last_line():
    log = lio.ForceLog()
    log.add((0.0, 0.0, 9.0)), log.add((0.0, 0.0, 11.0))
    log.line(ns(1.0), (0, 0, 0, 1))
    assert log.used == 2 and np.allclose(log.mean, (0, 0, 10.0)) and log.n == 0
