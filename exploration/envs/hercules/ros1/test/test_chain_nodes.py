"""Unit tests without ROS and without the simulator: drone command, ground truth readers, the drone's wide LiDAR."""
import importlib.util
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'src'))
from hercules_bridge import clouds  # noqa: E402
from hercules_bridge.frames import flip  # noqa: E402


def script(name):
    spec = importlib.util.spec_from_file_location(name, os.path.join(HERE, '..', 'scripts', name + '.py'))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


D, T = script('drone_command'), script('truth_subscribers')
LEVEL = (0.0, 0.0, 0.0, 1.0)


def test_take_off_then_hold_then_fly():
    a, z = D.Logic(), 0.15
    assert a.step(10.0) is None                                        # no odometry: the motors stay off
    seen, t, tracking = [], 10.0, False
    while t < 30.0:
        a.on_odometry(t, z, LEVEL)
        if t < 11.0:
            a.on_tracker('FINAL_STOP_ESTIMATOR_HOLD')                  # its hold point is on the ground
        a.on_command(t, (0.0, 0.0, -0.6), 0.1)                          # ... and it asks to go down there
        a.on_setpoint(t, 0.0 if t < 20.0 else z - 0.15)                 # the flight layer first holds the place on the ground
        if t > 16.0:
            a.on_tracker('TRACKING')
        tracking = t > 20.0
        c = a.step(t)
        if c is None:
            assert t < 12.0
        elif not tracking:
            assert c[2] >= 0.0 and c[:2] == (0.0, 0.0) and c[3] == 0.0  # never down before the first flight command
        else:
            assert np.allclose(c, (0, 0, -0.6, 0.1))
            break
        z += (c[2] if c else 0.0) * 0.02
        seen.append(a.phase)
        t += 0.02
    assert 1.70 <= z - 0.15 <= 1.82
    assert list(dict.fromkeys(seen)) == [D.GROUND, D.CLIMB, D.HOLD]


def test_tracker_already_tracking_during_the_climb():
    a = D.Logic()
    a.on_odometry(0.0, 0.0, LEVEL); a.on_tracker('TRACKING')
    a.step(3.0); a.on_odometry(9.0, 1.8, LEVEL)
    a.on_command(9.0, (0.3, 0.0, 0.0), 0.0); a.on_setpoint(9.0, 1.6)
    assert np.allclose(a.step(9.0), (0.3, 0, 0, 0)) and a.phase == D.FLY


def test_old_data_stops_the_drone():
    a = D.Logic()
    a.on_odometry(0.0, 0.0, LEVEL); a.step(2.5)
    a.on_odometry(9.0, 1.8, LEVEL); a.on_tracker('TRACKING'); a.on_setpoint(9.0, 1.7); a.on_command(9.0, (0.3, 0, 0), 0.0); a.step(9.0)
    assert a.step(9.2)[0] == 0.3 and a.step(9.4) == (0, 0, 0, 0)        # command older than 0.3 s
    a.on_command(9.7, (0.3, 0, 0), 0.0)
    assert a.step(9.7) == (0, 0, 0, 0)                                  # odometry older than 0.6 s


def test_heading_axes():
    yaw, pitch = math.radians(70), math.radians(8)
    q = (-math.sin(yaw / 2) * math.sin(pitch / 2), math.cos(yaw / 2) * math.sin(pitch / 2), math.sin(yaw / 2) * math.cos(pitch / 2), math.cos(yaw / 2) * math.cos(pitch / 2))
    v = D.heading_axes(q, (1.0, 0.0, 0.0))                              # nose 8 deg down (positive pitch): forward and down
    assert np.allclose(v, (math.cos(pitch), 0.0, -math.sin(pitch)))


def test_truth_readers():
    pub = [['/gazebo/model_states', ['/hercules_bridge']], ['/clock', ['/hercules_bridge']]]
    good = [['/gazebo/model_states', ['/sionna_observation', '/skid_link_relay', '/gt_diag_logger_12_34']], ['/clock', ['/robot1/x']]]
    r, w = T.judge(pub, good)
    assert len(r) == 3 and all(x[2] for x in r) and not w
    r, w = T.judge(pub + [['/robot3/aerial/ground_truth/body_odometry', ['/robot3/a']]], good + [['/gazebo/model_states', ['/robot1/world_offset_adapter']]])
    assert [x[1] for x in r if not x[2]] == ['/robot1/world_offset_adapter'] and w == [('/robot3/aerial/ground_truth/body_odometry', '/robot3/a')]


def test_upper_part_of_the_wide_lidar_is_the_tested_one():
    wide, old = clouds.Pattern(70, 512, -7.0 - 30 * 59.0 / 39, 52.0, 60), clouds.Pattern(40, 512, -7.0, 52.0, 60)
    assert np.abs(wide.directions[:, 30:] - old.directions).max() < 1e-6
    rng = np.random.RandomState(3)
    col, ch = (a.ravel() for a in np.meshgrid(np.arange(512), np.arange(70), indexing='ij'))
    keep = rng.rand(len(ch)) < 0.6
    col, ch, r = col[keep], ch[keep], (5 + 40 * rng.rand(keep.sum())).astype('f4')[:, None]
    sim = flip(wide.directions[col, ch] * r)
    up = clouds.build('livox_raw', *clouds.upper(sim, ch, col, 30), old)
    k = ch >= 30
    ref = clouds.build('livox_raw', sim[k], ch[k] - 30, col[k], old)
    assert up == ref and up[1] == 512 * 40


def test_inverted_cloud_turns_back():
    p = clouds.Pattern(70, 512, -7.0 - 30 * 59.0 / 39, 52.0, 60)
    ch, col = np.array([0, 69]), np.array([256, 300])
    sim = flip(p.directions[col, ch] * np.float32(4.0))
    dtype = clouds.LAYOUT['livox_raw'][0]
    a, b = (np.frombuffer(clouds.build('livox_raw', sim, ch, col, p, inverted=i)[0], dtype) for i in (False, True))
    assert np.array_equal(a['x'], b['x']) and np.array_equal(a['y'], -b['y']) and np.array_equal(a['z'], -b['z'])
    assert np.array_equal(a['beam_status'], b['beam_status']) and (a['beam_status'] == 1).sum() == 2
    assert a['z'][256 * 70] < 0 < b['z'][256 * 70]                      # the lowest ray points down; in the inverted axes up


def test_registration_view_puts_the_hits_where_they_are():
    v = script('registration_view')
    p = clouds.Pattern(70, 512, -7.0 - 30 * 59.0 / 39, 52.0, 60)
    ch, col = np.array([0, 40, 69, 5]), np.array([256, 300, 10, 100])
    r = np.float32([4.0, 9.0, 20.0, 0.5])[:, None]
    a = np.frombuffer(clouds.build('livox_raw', flip(p.directions[col, ch] * r), ch, col, p, inverted=True)[0], clouds.LAYOUT['livox_raw'][0])
    yaw = math.radians(30)
    q = (0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2))
    w = v.to_map(np.stack([a['x'], a['y'], a['z']], 1), a['beam_status'], [1.0, 2.0, 3.0], q)
    c, s = math.cos(yaw), math.sin(yaw)
    want = p.directions[col[:3], ch[:3]] * r[:3] @ np.array([[c, s, 0], [-s, c, 0], [0, 0, 1]]) + [1, 2, 3]
    assert len(w) == 3                                                  # misses and the point at 0.5 m are left out
    assert np.abs(np.sort(w, axis=0) - np.sort(want, axis=0)).max() < 1e-5
