"""Each backend that is built here, started by lio_backend.launch.py on a SYNTHETIC input: a robot in a box-shaped room
that stands for 3 s and then drives a gentle curve, IMU at 200 Hz without noise, 10 Hz scans of points at one instant.
Checked: gravity, one pose per scan after the first one, and the end pose within 0.10 m and 1 deg of the truth. This shows
that the launch file, the parameters and the topics fit together; the accuracy on recorded data is in the README.
A backend that is not installed (or KISS-IMU without its python packages) is skipped."""
import os
import subprocess
import sys

import numpy as np
import pytest
from ament_index_python.packages import PackageNotFoundError, get_package_prefix
from scipy.spatial.transform import Rotation

HERE = os.path.dirname(os.path.realpath(__file__))
NS = 1000000000
HALF = np.array([12.0, 9.0, 3.0])   # the room, m


def truth(t):
    """Position and yaw at t seconds: at rest until 3 s, then up to 0.5 m/s and 0.1 rad/s."""
    s = np.maximum(t - 3.0, 0.0)
    ramp = np.where(s < 1.0, s ** 3 - s ** 4 / 2, s - 0.5)   # smooth start: speed 3 s^2 - 2 s^3
    yaw = 0.1 * ramp
    return np.stack([5.0 * np.sin(yaw), 5.0 * (1 - np.cos(yaw)), 0 * yaw], -1), yaw


def make_input(folder, seconds=13.0):
    h = 1e-3
    ti = np.arange(0, seconds + 0.02, 0.005)
    p, yaw = truth(ti)
    acc = (truth(ti + h)[0] - 2 * p + truth(ti - h)[0]) / h ** 2 + [0, 0, 9.81]
    rate = (truth(ti + h)[1] - truth(ti - h)[1]) / (2 * h)
    f = Rotation.from_euler('z', yaw).inv().apply(acc)
    np.save(folder / 'imu_t.npy', 100 * NS + np.round(ti * 1e9).astype(np.int64))
    np.save(folder / 'imu.npy', np.column_stack([0 * rate, 0 * rate, rate, f, 0 * rate]))
    rng = np.random.default_rng(1)
    scans, points, n = [], [], 0
    for ts in np.arange(0.1, seconds, 0.1):
        d = rng.normal(size=(6000, 3))
        d /= np.linalg.norm(d, axis=1)[:, None]
        P, y = truth(np.array(ts))
        R = Rotation.from_euler('z', float(y))
        w = R.apply(d)
        with np.errstate(divide='ignore'):
            r = np.min((np.sign(w) * HALF - P) / w, axis=1)     # to the wall each ray meets first
        points.append(np.column_stack([d * r[:, None], np.full(len(d), 10.0)]).astype(np.float32))
        scans.append([100 * NS + int(round(ts * 1e9)), n, len(d)])
        n += len(d)
    np.save(folder / 'scans.npy', np.array(scans, dtype=np.int64))
    np.save(folder / 'points.npy', np.vstack(points))


def available(backend):
    package = {'fastlio': 'fast_lio', 'bievr': 'bievr_lio_ros2', 'kissimu': 'kiss_imu_ros2'}[backend]
    try:
        prefix = get_package_prefix(package)
    except PackageNotFoundError:
        return 'the package %s is not installed' % package
    if backend == 'bievr' and not os.path.exists(os.path.join(prefix, 'lib', package, 'process_topics')):
        return 'bievr_lio_ros2 was built without BIEVR-LIO'
    if backend == 'kissimu' and not os.path.isdir(os.environ.get('SKID_KISSIMU_PYTHONPATH') or '/kiss/.pydeps312'):
        return 'no KISS-IMU python packages (SKID_KISSIMU_PYTHONPATH)'
    return ''


@pytest.mark.parametrize('backend', ['fastlio', 'bievr', 'kissimu'])
def test_backend_on_a_synthetic_room(backend, tmp_path):
    why = available(backend)
    if why:
        pytest.skip(why)
    make_input(tmp_path)
    out = tmp_path / 'out'
    done = subprocess.run([sys.executable, os.path.join(HERE, 'replay', 'drive_ros2.py'), backend, str(tmp_path), str(out)],
                          stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, timeout=180,
                          env=dict(os.environ, PYTHONDONTWRITEBYTECODE='1'))
    log = (out / 'launch.log').read_text() if (out / 'launch.log').exists() else ''
    assert done.returncode == 0, done.stdout + log[-3000:]
    import json
    s = json.loads(done.stdout.strip().splitlines()[-1])
    assert s['launch_alive'] and not s['timeouts'], s
    assert s['core']['scans_without_pose_after_first'] == 0 and s['core']['first_scan'] <= 15, s
    assert s['final']['scans_without_pose_after_first'] == 0, s
    t, x = np.load(out / 'final_t.npy'), np.load(out / 'final.npy')
    P, yaw = truth((t[-1] - 100 * NS) * 1e-9)
    assert np.linalg.norm(x[-1, 1:4] - P) < 0.10, (x[-1, 1:4], P)
    turn = Rotation.from_quat(x[-1, 4:8]) * Rotation.from_euler('z', float(yaw)).inv()
    assert np.degrees(turn.magnitude()) < 1.0
