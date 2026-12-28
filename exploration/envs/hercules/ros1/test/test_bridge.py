"""Unit tests without ROS and without the simulator: python3 -m pytest test"""
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))
from hercules_bridge import clouds  # noqa: E402
from hercules_bridge.client import LostData, Stream  # noqa: E402
from hercules_bridge.frames import flip, flip_quat, rotate  # noqa: E402


def matrix(q):
    return np.stack([rotate(np.asarray(q, float), e) for e in np.eye(3)], 1)


def test_vectors():
    assert flip([0, 0, -9.81]).tolist() == [0, 0, 9.81]          # at rest the specific force points up
    assert flip([1, 2, 3]).tolist() == [1, -2, -3]               # right -> left, down -> up
    v = np.random.RandomState(0).randn(50, 3)
    assert np.allclose(flip(flip(v)), v)
    assert flip(np.zeros((2, 3), np.float32)).dtype == np.float32


def test_clockwise_yaw_in_the_simulator_is_negative_in_ros():
    a = np.radians(30)
    q = flip_quat([np.cos(a / 2), 0, 0, np.sin(a / 2)])          # +30 deg about down = clockwise from above
    assert np.allclose(matrix(q) @ [1, 0, 0], [np.cos(a), -np.sin(a), 0])


def test_rotation_and_vectors_change_together():
    rng, S = np.random.RandomState(1), np.diag([1.0, -1.0, -1.0])
    for _ in range(50):
        q = rng.randn(4)
        q /= np.linalg.norm(q)
        v = rng.randn(3)
        assert np.allclose(matrix(flip_quat(q)), S @ matrix(q) @ S)
        assert np.allclose(rotate(flip_quat(q), flip(v)), flip(rotate(q, v)))


def scan(pattern, keep, r=10.0):
    col, ch = np.meshgrid(np.arange(pattern.columns), np.arange(pattern.channels), indexing='ij')
    col, ch = col.ravel()[keep], ch.ravel()[keep]
    az = -np.radians(-180 + 360.0 * col / pattern.columns)       # simulator axes: forward right down
    el = np.arcsin(pattern.directions[0, ch, 2])
    xyz = r * np.stack([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), -np.sin(el)], 1)
    return xyz.astype('<f4'), ch.astype('<u2'), col.astype('<u2')


def test_pattern_matches_a_scan_in_simulator_axes():
    p = clouds.Pattern(40, 512, -7, 52, 60)
    xyz, ch, col = scan(p, slice(None))
    assert p.error(flip(xyz), ch, col) < 1e-6
    assert p.error(xyz, ch, col) > 0.1


def test_os1_layout_and_order():
    p = clouds.Pattern(64, 1024, -22.5, 22.5, 60)
    keep = np.random.RandomState(2).rand(64 * 1024) < 0.7
    xyz, ch, col = scan(p, keep)
    data, n, dense = clouds.build('os1', xyz, ch, col, p)
    a = np.frombuffer(data, clouds.LAYOUT['os1'][0])
    assert len(data) == 22 * n and n == keep.sum() and dense
    assert (a['time'] == 0).all()
    az = np.arctan2(a['y'], a['x'])
    el = np.arcsin(a['z'] / 10)
    assert np.allclose(el, np.radians(-22.5 + 45 * a['ring'] / 63.0), atol=1e-5)
    c = np.round(az / (2 * np.pi / 1024)).astype(int)
    c[c == 512] = -512
    k = c * 64 + a['ring']
    assert (np.diff(k) > 0).all()                               # azimuth, then ring, both rising


def test_drone_cloud_keeps_every_ray():
    p = clouds.Pattern(40, 512, -7, 52, 60)
    keep = np.random.RandomState(3).rand(40 * 512) < 0.4
    xyz, ch, col = scan(p, keep)
    data, n, dense = clouds.build('livox_raw', xyz, ch, col, p)
    a = np.frombuffer(data, clouds.LAYOUT['livox_raw'][0])
    r = np.sqrt(a['x'] ** 2 + a['y'] ** 2 + a['z'] ** 2)
    assert n == 40 * 512 and not dense and (a['beam_status'] == 1).sum() == keep.sum()
    assert np.allclose(r[a['beam_status'] == 1], 10, atol=1e-4) and np.allclose(r[a['beam_status'] == 2], 60, atol=1e-3)


def test_livox_cloud_has_the_hits_only():
    p = clouds.Pattern(40, 512, -7, 52, 60)
    xyz, ch, col = scan(p, slice(0, 1000))
    data, n, dense = clouds.build('livox', xyz, ch, col, p)
    assert n == 1000 and len(data) == 12000 and dense


def test_sensors_open_only_when_every_robot_is_still():
    from hercules_bridge.still import StillCheck
    c, opened, q = StillCheck(2), None, [1, 0, 0, 0]
    for k in range(1, 1400):
        t = 1000000000 + k * 5000000
        z = 0.3 - 0.1 * min(1.0, k / 1000.0)                   # robot 2 sinks for 5 s (to stamp 6 s)
        vz = -0.1 / 5 if k < 1000 else 0.0
        if c.add(t, [(np.zeros(3), q, np.zeros(3), np.zeros(3)), (np.array([1, 2, z]), q, np.array([0, 0, vz]), np.zeros(3))]):
            opened = t
            break
    assert opened is not None and 6.99e9 <= opened <= 7.01e9
    c = StillCheck(1)
    first = next(1000000000 + k * 5000000 for k in range(1, 1400) if c.add(1000000000 + k * 5000000, [(np.zeros(3), q, np.zeros(3), np.zeros(3))]))
    assert first == 6000000000


def stream():
    s = Stream(None, 'getImuSince', 'Go2', 1000, 5)
    s.check(0, 7, [1005, 1010])
    return s


def test_stream_accepts_a_continuous_reply():
    s = stream()
    s.check(0, 9, [])
    s.check(0, 9, [1015])
    assert s.last == 1015 and s.seq == 9 and s.count == 3


@pytest.mark.parametrize('reply', [(1, 9, [1015]), (0, 10, [1015]), (0, 9, [1020]), (0, 9, [1015, 1025])])
def test_stream_stops_on_any_loss(reply):
    with pytest.raises(LostData):
        stream().check(*reply)


def test_imu_pose_to_lidar_pose():
    import importlib.util
    src = open(os.path.join(os.path.dirname(__file__), '..', 'scripts', 'imu_to_lidar_odometry.py')).read()
    ns = {'np': np, 'rotate': rotate}
    exec(src[src.index('def move'):src.index("if __name__")], ns)
    t = np.array([-0.19, 0, 0.301])
    rng = np.random.RandomState(4)
    q = rng.randn(4)
    q /= np.linalg.norm(q)
    p = rng.randn(3)
    T, E = np.eye(4), np.eye(4)
    T[:3, :3], T[:3, 3], E[:3, 3] = matrix(q), p, t
    assert np.allclose(ns['move'](p, q, t), (np.linalg.inv(E) @ T @ E)[:3, 3])
