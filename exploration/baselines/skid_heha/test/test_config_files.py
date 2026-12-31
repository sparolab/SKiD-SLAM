#!/usr/bin/env python3
"""HEHA's parameter files (config/): one per scene, equal but for the box; and the count of the box's cells."""
import glob
import math
import os
import sys
import unittest

import yaml

HERE = os.path.dirname(os.path.realpath(__file__))
CONFIG = os.path.join(HERE, '..', 'config')
sys.path.insert(0, os.path.join(HERE, '..', 'scripts'))
import heha_instance  # noqa: E402


def load(name):
    with open(os.path.join(CONFIG, name + '.yaml')) as f:
        return yaml.safe_load(f)


def path(name):
    return os.path.join(CONFIG, name + '.yaml')


class ConfigFiles(unittest.TestCase):
    def test_only_the_box_differs(self):
        names = sorted(os.path.basename(p)[:-5] for p in glob.glob(path('*')))
        self.assertEqual(names, ['campus', 'campus_fence', 'indoor', 'mine', 'tunnel'])
        rest = []
        for name in names:
            d = load(name)
            node = d['mapping_node']['ros__parameters']
            box = node.pop('bounds')
            self.assertEqual(node.pop('skid_instance_margin', None), 0.0 if name == 'campus_fence' else None)
            self.assertTrue(all(a < b for a, b in zip(box['min'], box['max'])), name)
            rest.append(d)
        for name, d in zip(names, rest):
            self.assertEqual(d, rest[0], name)

    def test_the_fence_box_holds_the_fence(self):
        fence = os.path.join(HERE, *'../../../envs/gazebo/ros1/config/scene_fence.yaml'.split('/'))
        with open(fence) as f:
            corners = yaml.safe_load(f)['keep_in']
        box = load('campus_fence')['mapping_node']['ros__parameters']['bounds']
        for k in (0, 1):
            self.assertEqual(min(c[k] for c in corners), box['min'][k])
            self.assertEqual(max(c[k] for c in corners), box['max'][k])

    def test_cells(self):
        self.assertEqual(heha_instance.cells(path('campus')), 1133 * 1050 * 120)
        self.assertEqual(heha_instance.cells(path('campus'), 0.0), 1147 * 1063 * 133)          # 2 m on each side
        self.assertEqual(heha_instance.cells(path('campus_fence'), 0.0), 1103 * 1037 * 145)    # its margin is 0
        self.assertEqual(heha_instance.cells(path('tunnel'), math.pi), heha_instance.cells(path('tunnel'), 0.0))

    def test_the_limit(self):
        for name in ('campus', 'campus_fence', 'indoor', 'mine', 'tunnel'):
            self.assertEqual(heha_instance.check(path(name), [0.0, math.pi]), 0, name)
        self.assertEqual(heha_instance.check(path('campus_fence'), [0.0, math.pi / 4]), 1)


if __name__ == '__main__':
    unittest.main()
