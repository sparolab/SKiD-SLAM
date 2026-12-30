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


def flying(**kw):
    a = D.Logic(**kw)
    a.on_odometry(0.0, 0.0, LEVEL); a.step(2.5)
    a.on_odometry(9.0, 1.8, LEVEL); a.on_tracker('TRACKING'); a.on_setpoint(9.0, 1.7); a.on_command(9.0, (0.0, 0.0, 0.0), 0.0)
    assert a.step(9.0) == (0, 0, 0, 0) and a.phase == D.FLY
    return a


def attitude(yaw, pitch=0.0, roll=0.0):
    cy, sy, cp, sp, cr, sr = (f(x / 2) for x in (yaw, pitch, roll) for f in (math.cos, math.sin))
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)


def test_early_braking_off_is_the_equation_without_it():
    """The commands of 60 s with every phase, stops, old data and any attitude, compared bit for bit with the equation without early braking."""
    def before(q, v):
        x, y, z, w = q
        R = ((1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)),
             (2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)),
             (2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)))
        e, n, u = (sum(R[i][k] * v[k] for k in range(3)) for i in range(3))
        yaw = math.atan2(R[1][0], R[0][0])
        c, s = math.cos(yaw), math.sin(yaw)
        return c * e + s * n, -s * e + c * n, u
    rng, a, z, seen, flown = np.random.RandomState(5), D.Logic(), 0.15, set(), 0
    for i in range(3000):
        t = round(10 + 0.02 * i, 3)
        old = 40 < t < 42
        if not 50 < t < 51:
            q = attitude(*rng.uniform(-0.3, 0.3, 3) + [t / 5, 0, 0]); a.on_odometry(t, z, q); at = t
        if not old:
            v, r = tuple(rng.uniform(-0.6, 0.6, 3)), rng.uniform(-0.6, 0.6); a.on_command(t, v, r, tuple(rng.uniform(-0.8, 0.8, 3))); sent = t
        a.on_setpoint(t, z - 0.15)
        a.on_tracker('TRACKING' if t > 20 else 'FINAL_STOP_ESTIMATOR_HOLD')
        c = a.step(t); seen.add(a.phase)
        if a.phase == D.FLY:
            want = (0.0, 0.0, 0.0, 0.0) if t - sent > 0.3 or t - at > 0.6 else before(q, v) + (r,)
            assert c == want, t
            flown += want[3] != 0.0
        z = min(z + (c[2] if c and a.phase == D.CLIMB else 0.0) * 0.02, 1.95)
    assert seen == {D.GROUND, D.CLIMB, D.HOLD, D.FLY} and flown > 1500


def test_early_braking_adds_the_acceleration_of_the_path():
    a = flying(early_braking=True)
    for i in range(1, 200):
        t = 9.0 + 0.02 * i
        a.on_odometry(t, 1.8, LEVEL); a.on_command(t, (0.4, 0.0, 0.0), 0.2, (0.0, 0.0, 0.0)); c = a.step(t)
    assert np.allclose(c, (0.4, 0, 0, 0.2))                             # no acceleration: the tracker's own command
    for i in range(200, 300):
        t = 9.0 + 0.02 * i
        a.on_odometry(t, 1.8, LEVEL); a.on_command(t, (0.4, 0.0, 0.0), 0.2, (-0.5, 0.1, 0.0)); c = a.step(t)
    assert np.allclose(c, (0.4 - 0.35, 0.07, 0, 0.2))
    a.on_tracker('FINAL_STOP_ESTIMATOR_HOLD')                            # a stop, even if an acceleration were still in the message
    for i in range(300, 400):
        t = 9.0 + 0.02 * i
        a.on_odometry(t, 1.8, LEVEL); a.on_command(t, (0.4, 0.0, 0.0), 0.2, (-0.5, 0.1, 0.0)); c = a.step(t)
    assert np.allclose(c, (0.4, 0, 0, 0.2))


def test_early_braking_uses_the_axes_and_the_size_of_the_acceleration():
    """v and a come in body axes; whatever the drone's attitude, the same body command gives the same command in heading axes, and a counts up to 0.8 m/s2."""
    for q in (LEVEL, attitude(math.pi / 2), attitude(-2.5, 0.0, 0.0)):
        for size in (0.8, 3.0):
            a = flying(early_braking=True)
            for i in range(1, 200):
                t = 9.0 + 0.02 * i
                a.on_odometry(t, 1.8, q); a.on_command(t, (0.1, 0.0, 0.0), 0.0, (0.0, size, 0.0)); c = a.step(t)
            assert np.allclose(c, (0.1, 0.56, 0.0, 0.0)), (q, size, c)
    a, q = flying(early_braking=True), attitude(0.7, 0.3)               # nose down: forward in the body is forward and down
    for i in range(1, 200):
        t = 9.0 + 0.02 * i
        a.on_odometry(t, 1.8, q); a.on_command(t, (0.2, 0.0, 0.0), 0.0, (0.4, 0.0, 0.0)); c = a.step(t)
    assert np.allclose(c, (0.48 * math.cos(0.3), 0.0, -0.48 * math.sin(0.3), 0.0))


def test_early_braking_never_passes_the_limits():
    """Any velocity and acceleration inside the tracker's limits and beyond, a drone that turns and tilts, uneven ticks."""
    rng = np.random.RandomState(7)
    for spin in (0.0, 0.6, -3.0):
        a = flying(early_braking=True); t, was, at = 9.0, np.zeros(3), 9.0
        for i in range(20000):
            t += rng.choice([0.0, 0.0005, 0.02, 0.02, 0.02, 0.05, 0.25])
            q = attitude(spin * t, 0.2 * math.sin(t), 0.2 * math.cos(1.3 * t)); a.on_odometry(t, 1.8, q)
            size = 0.6 if i % 2 else 3.0
            if i % 7 == 0:
                v, acc = rng.uniform(-size, size, 3), rng.uniform(-size, size, 3)
            a.on_command(t, tuple(v), 0.0, tuple(acc) if i % 50 else (float('nan'), 0.0, 0.0))
            c = np.array(a.step(t)[:3]); yaw = math.atan2(*(D.rotation(q)[k][0] for k in (1, 0)))
            now = np.array([math.cos(yaw) * c[0] - math.sin(yaw) * c[1], math.sin(yaw) * c[0] + math.cos(yaw) * c[1], c[2]])
            assert np.linalg.norm(c) <= 0.6 + 1e-6
            assert np.linalg.norm(now - was) <= 0.8 * max(t - at, 0.001 if t > at else 0.0) + 1e-6, (t, t - at)
            was, at = now, t
        assert a.braking.bad > 100


def test_early_braking_leaves_hold_climb_and_old_data_alone():
    for early in (False, True):
        a, z, out = D.Logic(early_braking=early), 0.15, []
        for i in range(1000):                                           # the whole take-off, with accelerations that must not count
            t = 10 + 0.02 * i
            a.on_odometry(t, z, LEVEL); a.on_command(t, (0.0, 0.0, -0.6), 0.1, (0.5, 0.5, 0.5)); a.on_tracker('TRACKING'); a.on_setpoint(t, 0.0)
            c = a.step(t); out.append(c); z += (c[2] if c else 0.0) * 0.02
        assert a.phase == D.HOLD
        plain = out if not early else plain
    assert out == plain
    a = flying(early_braking=True)
    for i in range(1, 100):
        t = 9.0 + 0.02 * i
        a.on_odometry(t, 1.8, LEVEL); a.on_command(t, (0.5, 0.0, 0.0), 0.0, (0.1, 0.0, 0.0)); a.step(t)
    assert a.step(t + 0.31) == (0, 0, 0, 0)                              # the command is old: zero at once
    a.on_odometry(t + 0.4, 1.8, LEVEL); a.on_command(t + 0.4, (0.5, 0.0, 0.0), 0.0, (0.0, 0.0, 0.0))
    assert 0 < a.step(t + 0.4)[0] <= 0.8 * 0.1 + 1e-9                    # and it starts again from zero
    a.on_command(t + 1.2, (0.5, 0.0, 0.0), 0.0)
    assert a.step(t + 1.2) == (0, 0, 0, 0)                               # the odometry is old


def test_early_braking_says_what_it_did_once_per_path():
    a, told = flying(early_braking=True), []
    for i in range(1, 700):
        t = 9.0 + 0.02 * i
        acc = 0.5 if i < 60 or 300 <= i < 360 else -0.5 if 100 <= i < 160 or 400 <= i < 460 else 1e-4 if i < 160 or 300 <= i < 460 else 0.0
        a.on_odometry(t, 1.8, LEVEL); a.on_command(t, (0.6, 0.0, 0.0), 0.0, (acc, 0.0, 0.0)); a.step(t)
        told += [x for x in [a.braking.flown(t)] if x]
    assert len(told) == 2 and all(abs(x['largest_term'] - 0.35) < 1e-9 and x['limited_speed'] > 50 and x['limited_change'] > 0 for x in told)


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
