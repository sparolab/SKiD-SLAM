#!/usr/bin/env python3
"""This environment's registration program behind this package's pipes (src/skid_muitare/merge/register.py): two
samples of one scene in two frames give the transform target <- source, and two different scenes are refused.
The program: SKID_KISS_REGISTER, or skid_kiss_register beside the environment's merge node (an image that was built
before the program existed has none: give its path)."""
import os
import sys
import unittest

import numpy as np

HERE = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'src'))
from skid_muitare.merge.register import Register  # noqa: E402


def program():
    path = os.environ.get('SKID_KISS_REGISTER', '')
    if not path:
        import roslib.packages
        path = (roslib.packages.find_node('skid_slam', 'skid_kiss_register') or [''])[0]
    return path


def scene(seed, n=9000):
    """Points on the floor, the walls and some boxes of a yard, 40 m x 30 m: nothing repeats."""
    rng = np.random.RandomState(seed)
    boxes = [(rng.uniform(-16, 16), rng.uniform(-11, 11), rng.uniform(1, 4), rng.uniform(1, 4), rng.uniform(1, 3)) for _ in range(9)]
    points = []
    while len(points) < n:
        kind = rng.rand()
        if kind < 0.3:
            points.append([rng.uniform(-20, 20), rng.uniform(-15, 15), 0.0])
        elif kind < 0.55:
            side = rng.randint(4)
            x, y = (rng.uniform(-20, 20), (-15, 15)[side % 2]) if side < 2 else ((-20, 20)[side % 2], rng.uniform(-15, 15))
            points.append([x, y, rng.uniform(0, 4)])
        else:
            cx, cy, sx, sy, h = boxes[rng.randint(len(boxes))]
            face = rng.randint(5)
            u, v = rng.uniform(-0.5, 0.5, 2)
            p = {0: [cx + sx / 2, cy + sy * u, h * (v + 0.5)], 1: [cx - sx / 2, cy + sy * u, h * (v + 0.5)],
                 2: [cx + sx * u, cy + sy / 2, h * (v + 0.5)], 3: [cx + sx * u, cy - sy / 2, h * (v + 0.5)],
                 4: [cx + sx * u, cy + sy * v, h]}[face]
            points.append(p)
    return np.array(points) + rng.normal(0, 0.01, (n, 3))


def transform(yaw, t):
    T = np.eye(4)
    T[:2, :2] = [[np.cos(yaw), -np.sin(yaw)], [np.sin(yaw), np.cos(yaw)]]
    T[:3, 3] = t
    return T


def far_first(points):
    """As the stage hands a cloud over: the points at least 3 m from the sensor (the origin) first."""
    far = np.linalg.norm(points, axis=1) >= 3.0
    return np.vstack([points[far], points[~far]]), int(far.sum())


class RegisterProgram(unittest.TestCase):
    def setUp(self):
        path = program()
        self.assertTrue(path and os.path.exists(path), 'no skid_kiss_register (SKID_KISS_REGISTER, or beside the merge node)')
        self.register = Register(path)

    def tearDown(self):
        self.register.close()

    def test_one_scene_in_two_frames_gives_target_from_source(self):
        world = scene(1)
        T = transform(0.5, [6.0, -3.0, 0.3])                     # target frame <- source frame
        target, target_far = far_first(world[0::2])
        source = world[1::2]
        source = (source - T[:3, 3]) @ T[:3, :3]                 # the other half of the points, in the source frame
        source, source_far = far_first(source)
        accepted, found, info = self.register(target, target_far, source, source_far)
        print('registration: accepted %s, %s' % (accepted, info))
        self.assertTrue(accepted, info)
        self.assertLess(np.linalg.norm(found[:3, 3] - T[:3, 3]), 0.1, found)
        self.assertLess(np.degrees(np.arccos(min(1.0, (np.trace(found[:3, :3].T @ T[:3, :3]) - 1) / 2))), 1.0)
        self.assertGreater(info['share'], 0.5)
        # the same pair again through the same process, then the pair the other way round: the inverse
        again = self.register(target, target_far, source, source_far)
        self.assertTrue(again[0] and np.allclose(again[1], found, atol=0.05))
        back = self.register(source, source_far, target, target_far)
        self.assertTrue(back[0] and np.allclose(back[1] @ found, np.eye(4), atol=0.1), back[1] @ found)
        self.assertEqual((self.register.calls, self.register.failures), (3, 0))

    def test_two_places_are_refused(self):
        a, a_far = far_first(scene(2))
        b, b_far = far_first(scene(3))
        accepted, _, info = self.register(a, a_far, b, b_far)
        print('two places: accepted %s, %s' % (accepted, info))
        self.assertFalse(accepted, info)

    def test_too_few_points_are_refused_and_the_program_goes_on(self):
        few = scene(4, 150)
        self.assertFalse(self.register(few, 150, few, 150)[0])
        world = scene(5)                  # two samples of one place, not one cloud against itself: with a residual of
        target, target_far = far_first(world[0::2])    # exactly zero the program's fine step does not always say "converged"
        source, source_far = far_first(world[1::2])
        self.assertTrue(self.register(target, target_far, source, source_far)[0])


if __name__ == '__main__':
    unittest.main()
