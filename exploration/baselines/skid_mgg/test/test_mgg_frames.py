"""mgg_frames: the teammate transforms of mgg_frames_bridge.py (SKID_MGG_FRAMES=gt|merge)."""
import math
import os
import sys
import unittest

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'scripts'))
import mgg_frames  # noqa: E402


def rz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def ry(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])


def apply(T, p):
    return T[0] @ np.asarray(p, float) + T[1]


class TestQuaternions(unittest.TestCase):
    def test_round_trip(self):
        for R in (np.eye(3), rz(2.5), rz(-3.0) @ ry(0.4), ry(math.pi - 0.01), rz(math.pi)):
            q = mgg_frames.quaternion_of(R)
            self.assertAlmostEqual(np.linalg.norm(q), 1.0, places=12)
            self.assertGreaterEqual(q[3], 0.0)
            np.testing.assert_allclose(mgg_frames.rotation_of(*q), R, atol=1e-9)

    def test_zero_quaternion(self):
        with self.assertRaises(ValueError):
            mgg_frames.rotation_of(0, 0, 0, 0)


class TestRelative(unittest.TestCase):
    def test_point_of_mate_lands_on_same_world_point(self):
        world_from_a = (rz(0.7) @ ry(0.05), np.array([4.9, -45.3, 1.9]))
        world_from_b = (rz(-1.2), np.array([-20.0, -27.0, 1.93]))
        a_from_b = mgg_frames.relative(world_from_a, world_from_b)
        p_b = np.array([3.0, -1.0, 0.4])
        np.testing.assert_allclose(apply(world_from_a, apply(a_from_b, p_b)), apply(world_from_b, p_b), atol=1e-9)

    def test_inverse(self):
        T = (rz(1.0) @ ry(0.2), np.array([1.0, 2.0, 3.0]))
        I = mgg_frames.compose(T, mgg_frames.inverse(T))
        np.testing.assert_allclose(I[0], np.eye(3), atol=1e-12)
        np.testing.assert_allclose(I[1], np.zeros(3), atol=1e-12)

    def test_teammate_transforms(self):
        frames = {'robot1': (np.eye(3), np.zeros(3)), 'robot2': (rz(0.5), np.array([1.0, 0.0, 0.0])),
                  'robot3': (rz(1.0), np.array([0.0, 2.0, 0.0]))}
        out = mgg_frames.teammate_transforms('robot2', frames)
        self.assertEqual(sorted(out), ['robot1', 'robot3'])
        np.testing.assert_allclose(apply(out['robot1'], [1.0, 0.0, 0.0]),
                                   apply(mgg_frames.inverse(frames['robot2']), [1.0, 0.0, 0.0]), atol=1e-12)

    def test_own_merge_state_rows(self):
        # a robot's own merge state (/<robot>/skid/map_merge/state): itself with the identity, each aligned teammate
        # as T_self_from_mate. The teammate transform is then that row, unchanged.
        T = (mgg_frames.rotation_of(0.0, 0.0, 0.3826834, 0.9238795), np.array([4.0, -2.0, 0.5]))
        rows = {'robot1': (np.eye(3), np.zeros(3)), 'robot2': T}
        out = mgg_frames.teammate_transforms('robot1', rows)
        self.assertEqual(list(out), ['robot2'])
        np.testing.assert_allclose(out['robot2'][0], T[0], atol=1e-12)
        np.testing.assert_allclose(out['robot2'][1], T[1], atol=1e-12)
        # before any alignment the state holds the robot alone: no teammate
        self.assertEqual(mgg_frames.teammate_transforms('robot1', {'robot1': (np.eye(3), np.zeros(3))}), {})

    def test_unaligned_robot_has_no_teammates(self):
        # merge: until this robot is aligned, every teammate is absent (its graph is dropped)
        frames = {'robot1': (np.eye(3), np.zeros(3)), 'robot3': (rz(1.0), np.zeros(3))}
        self.assertEqual(mgg_frames.teammate_transforms('robot2', frames), {})

    def test_robot_list(self):
        self.assertEqual(mgg_frames.robot_list(' robot1, robot2 ,,'), ['robot1', 'robot2'])
        self.assertEqual(mgg_frames.robot_list(''), [])


class TestStartFrames(unittest.TestCase):
    def test_first_transform_is_kept(self):
        # SKID_MGG_FRAMES=gt: the start frame of a robot is read once; a later message does not move it
        start = mgg_frames.StartFrames()
        first = (np.eye(3), np.array([1.0, 2.0, 0.0]))
        later = (np.eye(3), np.array([9.0, 9.0, 9.0]))
        self.assertTrue(start.give('robot2', first))
        self.assertFalse(start.give('robot2', later))
        np.testing.assert_allclose(start.frames['robot2'][1], [1.0, 2.0, 0.0])
        self.assertTrue(start.give('robot1', later))
        self.assertEqual(sorted(start.frames), ['robot1', 'robot2'])


class TestWorldFromMap(unittest.TestCase):
    def setUp(self):
        self.world_from_map = (rz(0.8) @ ry(0.02), np.array([10.0, -5.0, 1.0]))
        self.mount = np.array([0.25, 0.0, 0.45])

    def pair(self, map_from_sensor, jitter=0.0):
        """Model pose in the world and odometry for the sensor at map_from_sensor."""
        world_from_sensor = mgg_frames.compose(self.world_from_map, map_from_sensor)
        model_R = world_from_sensor[0]
        model_p = world_from_sensor[1] - model_R @ self.mount + np.array([jitter, 0.0, 0.0])
        return model_R, model_p, map_from_sensor[0], map_from_sensor[1]

    def test_exact_from_standing_robot(self):
        est = mgg_frames.WorldFromMap(self.mount, needed=5)
        pose = (rz(0.3), np.array([0.0, 0.0, 0.0]))
        results = [est.add(*self.pair(pose)) for _ in range(5)]
        self.assertTrue(all(r is None for r in results[:4]))
        R, t = results[4]
        np.testing.assert_allclose(R, self.world_from_map[0], atol=1e-9)
        np.testing.assert_allclose(t, self.world_from_map[1], atol=1e-9)
        # fixed once estimated
        self.assertIs(est.add(*self.pair(pose, jitter=5.0)), results[4])

    def test_spread_starts_again(self):
        est = mgg_frames.WorldFromMap(self.mount, needed=4, max_spread_m=0.05)
        pose = (rz(0.3), np.zeros(3))
        out = [est.add(*self.pair(pose, jitter=0.2 * (i % 2))) for i in range(4)]
        self.assertTrue(all(r is None for r in out))
        self.assertEqual(est.samples, [])
        out = [est.add(*self.pair(pose)) for _ in range(4)]
        self.assertIsNotNone(out[-1])

    def test_moving_robot_same_estimate(self):
        # the odometry and the model move together: every pair gives the same transform
        est = mgg_frames.WorldFromMap(self.mount, needed=3)
        res = None
        for k in range(3):
            res = est.add(*self.pair((rz(0.1 * k), np.array([0.5 * k, 0.1 * k, 0.0]))))
        np.testing.assert_allclose(res[1], self.world_from_map[1], atol=1e-9)

    def test_mean_transform_rotation_is_orthonormal(self):
        Ts = [(rz(0.5 + d), np.array([d, 0.0, 0.0])) for d in (-0.002, 0.0, 0.002)]
        R, t, sm, sr = mgg_frames.mean_transform(Ts)
        np.testing.assert_allclose(R @ R.T, np.eye(3), atol=1e-12)
        self.assertAlmostEqual(np.linalg.det(R), 1.0, places=12)
        self.assertAlmostEqual(sm, 0.002, places=9)
        self.assertAlmostEqual(sr, 0.002, places=6)


if __name__ == '__main__':
    unittest.main()
