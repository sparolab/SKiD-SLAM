"""bievr_odom_relay.py (SKID_R2_LIO_BACKEND=bievr): the zero per-point time field appended to the gated cloud, the
start check on the gated IMU window before BIEVR-LIO's first pose (standing: relay starts; moving, short window, an
attitude that disagrees with the still IMU, or no pose at all: failed, nothing published) and the poses relative to
the first pose on the gated scans' stamps (camera_init -> body). ROS-free part only (BievrRelay, timed_cloud).

    python3 -m pytest -p no:cacheprovider exploration/envs/common/ros1/skid_exploration/test/test_bievr_odom_relay.py
"""
import importlib.util
import os
import sys

import numpy as np
import pytest
from scipy.spatial.transform import Rotation as Rot

sys.dont_write_bytecode = True
_PATH = os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', 'scripts', 'bievr_odom_relay.py')
_spec = importlib.util.spec_from_file_location('bievr_odom_relay', _PATH)
bv = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(bv)

NS = 1000000000
G = 9.8
# start attitude of the standing robot: BIEVR-LIO's world is gravity-aligned, so its first pose carries this tilt
R0 = Rot.from_euler('xyz', [1.4, -0.9, 0.0], degrees=True)
P0 = np.array([0.02, -0.01, 0.0])
GATE = 11.974          # the gate opens here; the first scans follow at 10 Hz
SCAN0 = 12.04
T0 = 12.24             # BIEVR-LIO's first pose: the third gated scan (imu.t_init 0.2 s)


def ns(t):
    return int(round(t * NS))


def mat(rotation):
    """Rotation matrix (the image's scipy 1.3 has no Rotation.as_matrix)."""
    return rotation.apply(np.eye(3)).T


def still_imu(relay, t_from, t_to, R=R0, rate=200.0, noise=2e-4, seed=0, gyro=(0.0, 0.0, 0.0), chatter=0.0):
    """Standing IMU samples: specific force = R^T (0, 0, g) in the IMU frame; chatter = alternating +- on z (the
    simulated ANYmal's 100 Hz accelerometer ripple while it stands)."""
    rng = np.random.default_rng(seed)
    f = R.inv().apply([0.0, 0.0, G])
    out = []
    for k in range(int(round((t_to - t_from) * rate)) + 1):
        ripple = np.array([0.0, 0.0, chatter if k % 2 else -chatter])
        out += relay.add_imu(ns(t_from + k / rate), np.array(gyro) + rng.normal(0, noise, 3),
                             f + ripple + rng.normal(0, noise, 3))
    return out


def scans(relay, t_from, count, period=0.1):
    return [relay.add_scan(ns(t_from + k * period)) for k in range(count)]


def started(**kwargs):
    r = bv.BievrRelay(**kwargs)
    scans(r, SCAN0, 3)
    still_imu(r, GATE, T0 + 0.01)
    out = r.add_pose(ns(T0), P0, R0.as_quat())
    assert r.state == 'ok' and len(out) == 1
    return r, out


# ------------------------------------------------------------------------------------------------ timed cloud
def test_timed_cloud_appends_a_zero_float32_time_field_and_keeps_the_points():
    fields = [('x', 0, 7, 1), ('y', 4, 7, 1), ('z', 8, 7, 1), ('intensity', 16, 7, 1)]   # PCL PointXYZI, step 32
    raw = np.zeros((5, 32), dtype=np.uint8)
    xyz = np.arange(15, dtype=np.float32).reshape(5, 3) + 0.25
    raw[:, :12] = xyz.view(np.uint8).reshape(5, 12)
    raw[:, 16:20] = np.full(5, 7.5, np.float32).view(np.uint8).reshape(5, 4)
    out_fields, step, data = bv.timed_cloud(fields, 32, raw.tobytes())
    assert out_fields == fields + [('time', 32, 7, 1)] and step == 36 and len(data) == 5 * 36
    got = np.frombuffer(data, dtype=np.uint8).reshape(5, 36)
    assert np.array_equal(got[:, :32], raw)
    assert np.array_equal(got[:, 32:36].copy().view(np.float32)[:, 0], np.zeros(5, np.float32))


def test_timed_cloud_of_an_empty_cloud_is_empty():
    out_fields, step, data = bv.timed_cloud([('x', 0, 7, 1), ('y', 4, 7, 1), ('z', 8, 7, 1)], 12, b'')
    assert step == 16 and data == b'' and out_fields[-1] == ('time', 12, 7, 1)


@pytest.mark.parametrize('name', ['t', 'time', 'timestamp'])
def test_a_cloud_that_has_a_time_field_is_passed_on_unchanged(name):
    assert bv.timed_cloud([('x', 0, 7, 1), ('y', 4, 7, 1), ('z', 8, 7, 1), (name, 12, 7, 1)], 16, b'\0' * 32) is None


def test_timed_cloud_refuses_data_that_is_not_whole_points():
    with pytest.raises(ValueError):
        bv.timed_cloud([('x', 0, 7, 1)], 16, b'\0' * 30)


# ------------------------------------------------------------------------------------------------ start check
def test_standing_start_passes_and_first_pose_is_identity_on_the_scan_stamp():
    r, out = started()
    assert r.check['ok'] and r.check['reason'] == ''
    assert r.check['span'] >= 0.18 and r.check['mismatch_deg'] < 0.01
    assert r.check['tilt_deg'] == pytest.approx(np.degrees(np.arccos(R0.apply([0, 0, 1])[2])), abs=0.01)
    t, P, Q = out[0]
    assert t == ns(T0)
    assert np.allclose(P, 0.0, atol=1e-12) and np.allclose(mat(Rot.from_quat(Q)), np.eye(3), atol=1e-12)
    assert r.counts['scans_without_pose'] == 2      # the two scans BIEVR-LIO used to initialise


def test_the_start_waits_for_the_imu_to_reach_the_first_pose():
    r = bv.BievrRelay()
    scans(r, SCAN0, 3)
    still_imu(r, GATE, T0 - 0.1)
    assert r.add_pose(ns(T0), P0, R0.as_quat()) == [] and r.state == 'waiting'
    out = still_imu(r, T0 - 0.095, T0 + 0.01)
    assert r.state == 'ok' and len(out) == 1 and out[0][0] == ns(T0)


def test_standing_chatter_of_the_simulated_anymal_is_still_a_standstill():
    # rG0jWU: +-0.6 m/s^2 alternating on the accelerometer with a quiet gyro (acc std 0.74 m/s^2 over the window)
    r = bv.BievrRelay()
    scans(r, SCAN0, 3)
    still_imu(r, GATE, T0 + 0.01, chatter=0.7)
    assert len(r.add_pose(ns(T0), P0, R0.as_quat())) == 1 and r.state == 'ok'
    assert 0.6 < r.check['acc_std'] < 0.8


def test_a_moving_robot_fails_the_start_and_nothing_is_published():
    r = bv.BievrRelay()
    scans(r, SCAN0, 3)
    rng = np.random.default_rng(1)
    for k in range(60):
        r.add_imu(ns(GATE + k / 200.0), rng.normal(0, 0.3, 3), R0.inv().apply([0, 0, G]) + rng.normal(0, 1.0, 3))
    assert r.add_pose(ns(T0), P0, R0.as_quat()) == []
    assert r.state == 'failed' and r.check['reason'] == 'moving'
    assert r.add_pose(ns(T0 + 0.1), P0, R0.as_quat()) == []
    assert r.counts['poses_out'] == 0


def test_a_window_shorter_than_the_initialisation_fails_the_start():
    r = bv.BievrRelay()
    scans(r, SCAN0, 3)
    still_imu(r, T0 - 0.1, T0 + 0.01)
    assert r.add_pose(ns(T0), P0, R0.as_quat()) == []
    assert r.state == 'failed' and r.check['reason'] == 'short_imu_window'


def test_no_imu_at_all_fails_the_start_once_the_poses_have_run_past_the_wait():
    r = bv.BievrRelay()
    scans(r, SCAN0, 10)
    assert r.add_pose(ns(T0), P0, R0.as_quat()) == [] and r.state == 'waiting'
    assert r.add_pose(ns(T0 + 0.6), P0, R0.as_quat()) == []
    assert r.state == 'failed' and r.check['reason'] == 'short_imu_window'


def test_a_first_pose_that_disagrees_with_the_still_imu_fails_the_start():
    r = bv.BievrRelay()
    scans(r, SCAN0, 3)
    still_imu(r, GATE, T0 + 0.01)
    wrong = Rot.from_euler('xyz', [1.4 + 3.0, -0.9, 0.0], degrees=True)
    assert r.add_pose(ns(T0), P0, wrong.as_quat()) == []
    assert r.state == 'failed' and r.check['reason'] == 'gravity_mismatch'
    assert r.check['mismatch_deg'] == pytest.approx(3.0, abs=0.05)


def test_the_gravity_mismatch_check_can_be_switched_off():
    r = bv.BievrRelay(max_gravity_mismatch_deg=0.0)
    scans(r, SCAN0, 3)
    still_imu(r, GATE, T0 + 0.01)
    wrong = Rot.from_euler('xyz', [4.4, -0.9, 0.0], degrees=True)
    assert len(r.add_pose(ns(T0), P0, wrong.as_quat())) == 1 and r.state == 'ok'


def test_no_pose_within_the_timeout_fails_the_start():
    r = bv.BievrRelay(init_timeout_s=5.0)
    alive = scans(r, SCAN0, 51)                      # scans up to 5.0 s after the first one: still waiting
    assert all(alive) and r.state == 'waiting'
    assert r.add_scan(ns(SCAN0 + 5.1)) is False
    assert r.state == 'failed' and r.check['reason'] == 'no_pose' and r.check['scans'] == 52
    assert 'no pose from BIEVR-LIO 5.1 s (52 gated scans)' in bv.describe(r.check)
    assert r.add_pose(ns(SCAN0 + 5.1), P0, R0.as_quat()) == []


def test_a_pose_that_waits_for_its_imu_does_not_time_out():
    r = bv.BievrRelay(init_timeout_s=1.0, imu_wait_s=100.0)
    scans(r, SCAN0, 3)
    assert r.add_pose(ns(T0), P0, R0.as_quat()) == []
    assert all(scans(r, SCAN0 + 0.3, 30)) and r.state == 'waiting'


# ------------------------------------------------------------------------------------------------ relay
def test_poses_are_relative_to_the_first_pose():
    r, _ = started()
    rng = np.random.default_rng(3)
    for k in range(1, 40):
        t = T0 + 0.1 * k
        r.add_scan(ns(t))
        Rk = Rot.from_euler('zyx', rng.uniform(-40, 40, 3), degrees=True)
        Pk = rng.uniform(-5, 5, 3)
        out = r.add_pose(ns(t), Pk, Rk.as_quat())
        assert len(out) == 1
        _, P, Q = out[0]
        assert np.allclose(P, R0.inv().apply(Pk - P0), atol=1e-12)
        assert np.allclose(mat(Rot.from_quat(Q)), mat(R0.inv() * Rk), atol=1e-12)
        # camera_init = the first IMU frame: composing back with the first pose gives BIEVR-LIO's pose
        assert np.allclose(R0.apply(P) + P0, Pk, atol=1e-12)


def test_the_output_stamp_is_the_gated_scan_stamp():
    r, _ = started()
    r.add_scan(ns(12.339))
    out = r.add_pose(ns(12.339) + 400000, P0, R0.as_quat())      # 0.4 ms off: snapped to the scan
    assert [o[0] for o in out] == [ns(12.339)]
    r.add_scan(ns(12.44))
    assert r.add_pose(ns(12.44) + 3000000, P0, R0.as_quat()) == []   # 3 ms off: not a scan's pose
    assert r.counts['unmatched'] == 1 and r.counts['poses_out'] == 2


def test_one_pose_per_scan_and_stamps_strictly_increase():
    r, _ = started()
    r.add_scan(ns(12.34))
    assert len(r.add_pose(ns(12.34), P0, R0.as_quat())) == 1
    assert r.add_pose(ns(12.34), P0, R0.as_quat()) == []            # the scan has its pose
    assert r.add_pose(ns(12.24), P0, R0.as_quat()) == []            # an older stamp
    assert r.counts['unmatched'] == 2 and r.counts['poses_out'] == 2
    r.add_scan(ns(12.34))                                           # a repeated scan stamp is not a new scan
    assert r.counts['scans'] == 4


def test_a_scan_gap_and_scans_without_a_pose_are_counted_not_filled():
    r, _ = started()
    before = r.counts['scans_without_pose']
    for t in (12.34, 12.44, 12.54):
        r.add_scan(ns(t))
    assert r.scans_waiting() == 2
    assert len(r.add_pose(ns(12.54), P0, R0.as_quat())) == 1        # BIEVR-LIO skipped two scans
    assert r.counts['scans_without_pose'] == before + 2 and r.scans_waiting() == 0
    r.add_scan(ns(17.13))                                           # the bag's own 4.6 s scan gap
    out = r.add_pose(ns(17.13), P0 + [1, 0, 0], R0.as_quat())
    assert [o[0] for o in out] == [ns(17.13)]


@pytest.mark.parametrize('P,Q', [((np.nan, 0, 0), (0, 0, 0, 1)), ((0, 0, 0), (0, 0, 0, 2)), ((0, 0), (0, 0, 0, 1)),
                                 ((0, 0, 0), (0, 0, np.inf, 1))])
def test_bad_poses_are_dropped(P, Q):
    r, _ = started()
    r.add_scan(ns(12.34))
    assert r.add_pose(ns(12.34), P, Q) == []
    assert len(r.add_pose(ns(12.34), P0, R0.as_quat())) == 1


def test_recorded_first_window_numbers_pass():
    # HvnWsl / rG0jWU live replays: 0.196 s window, gyro std 0.0003 / 0.0007, acc std 0.001 / 0.74, mismatch 0.0006
    # / 0.22 deg against the 0.2 s mean
    r = bv.BievrRelay()
    scans(r, SCAN0, 3)
    still_imu(r, GATE, T0 + 0.01, chatter=0.74)
    off = Rot.from_euler('xyz', [1.4 + 0.22, -0.9, 0.0], degrees=True)
    assert len(r.add_pose(ns(T0), P0, off.as_quat())) == 1
    assert r.check['mismatch_deg'] == pytest.approx(0.22, abs=0.03)
