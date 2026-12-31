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
        self.assertEqual(names, ['campus', 'campus_fence', 'hercules_city', 'hercules_town', 'indoor', 'mine', 'tunnel'])
        names = [n for n in names if not n.startswith('hercules_')]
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

    def test_town_and_city_differ_in_the_box_and_the_robots(self):
        def flat(d, at=''):
            for k, v in d.items():
                yield from flat(v, at + '/' + k) if isinstance(v, dict) else [(at + '/' + k, v)]
        campus, town, city = (dict(flat(load(n))) for n in ('campus', 'hercules_town', 'hercules_city'))
        differ = {k: v for k, v in town.items() if campus.get(k) != v}
        self.assertEqual(set(campus), set(town))
        self.assertEqual({k: v for k, v in differ.items() if '/bounds/' not in k}, {
            '//**/ros__parameters/robot1/sensor_height': 0.574, '//**/ros__parameters/robot1/radius': 0.50,
            '//**/ros__parameters/robot2/sensor_height': 0.467, '//**/ros__parameters/robot2/radius': 0.35,
            **{k: v for k, v in differ.items() if k.endswith(('/speed', '/max_step'))}})
        steps = {k.split('/')[-2:][0] + ' ' + k.split('/')[-1]: v for k, v in town.items() if '/robot' in k and k.endswith(('/speed', '/max_step', '/stairs'))}
        self.assertEqual(steps, {'robot1 speed': 0.5, 'robot1 max_step': 0.15, 'robot1 stairs': False,
                                 'robot2 speed': 0.5, 'robot2 max_step': 0.17, 'robot2 stairs': True})
        self.assertEqual({k for k in town if town[k] != city[k]}, {k for k in town if '/bounds/' in k})

    def test_the_boxes_of_town_and_city_hold_the_map(self):
        import json
        for name in ('town', 'city'):
            with open(os.path.join(HERE, '..', '..', '..', 'envs', 'hercules', 'ros1', 'maps', name + '.json')) as f:
                starts = json.load(f)['starts']
            with open(os.path.join(HERE, '..', '..', 'skid_mtare', 'config', 'places.yaml')) as f:
                x0, y0, x1, y1 = yaml.safe_load(f)['places']['hercules_' + name]
            box = load('hercules_' + name)['mapping_node']['ros__parameters']['bounds']
            for (x, y, _), at in zip(starts.values(), starts):
                self.assertTrue(box['min'][0] < x < box['max'][0] and box['min'][1] < y < box['max'][1], (name, at))
            for low, high, a, b in ((box['min'][0], box['max'][0], x0, x1), (box['min'][1], box['max'][1], y0, y1)):
                self.assertTrue(low <= a + 1e-9 and high >= b - 0.02, name)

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
        for name in ('campus', 'campus_fence', 'hercules_city', 'hercules_town', 'indoor', 'mine', 'tunnel'):
            self.assertEqual(heha_instance.check(path(name), [0.0, math.pi]), 0, name)
        self.assertEqual(heha_instance.check(path('campus_fence'), [0.0, math.pi / 4]), 1)


if __name__ == '__main__':
    unittest.main()
