#!/usr/bin/env python3
"""mtare_frame.py: the own frame <-> shared frame arithmetic and the cell grid check (no ROS)."""
import math
import os
import struct
import sys
import unittest
from collections import namedtuple

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'scripts'))
import mtare_frame as m  # noqa: E402

Field = namedtuple('Field', 'name offset datatype')


class Frame(unittest.TestCase):
    spawn = (-20.0, -27.0, math.pi / 2)

    def test_point_there_and_back(self):
        x, y = m.own_to_shared(3.0, 1.0, self.spawn)   # 3 m ahead of a robot facing +y, 1 m to its left
        self.assertAlmostEqual(x, -21.0)
        self.assertAlmostEqual(y, -24.0)
        bx, by = m.shared_to_own(x, y, self.spawn)
        self.assertAlmostEqual(bx, 3.0)
        self.assertAlmostEqual(by, 1.0)

    def test_no_turn_is_a_shift(self):
        self.assertEqual(m.own_to_shared(2.0, -1.0, (4.9, -45.3, 0.0)), (6.9, -46.3))

    def test_heading(self):
        q = m.yaw_times((0.0, 0.0, 0.0, 1.0), math.pi / 2)   # looking along own x -> along shared y
        self.assertAlmostEqual(2 * math.atan2(q[2], q[3]), math.pi / 2)
        q = m.yaw_times((0.0, 0.0, math.sin(0.2), math.cos(0.2)), 0.3)
        self.assertAlmostEqual(2 * math.atan2(q[2], q[3]), 0.7)
        self.assertAlmostEqual(sum(v * v for v in q), 1.0)

    def test_cloud_moves_x_y_only(self):
        fields = [Field('x', 0, 7), Field('y', 4, 7), Field('z', 8, 7), Field('intensity', 16, 7)]
        step = 20
        data = b''.join(struct.pack('<fffIf', x, y, z, 0xDEADBEEF, i) for x, y, z, i in [(3, 1, 0.5, 7), (0, 0, -1, 9)])
        out = m.cloud_to_shared(data, step, m.cloud_xyz_offsets(fields), self.spawn)
        rows = [struct.unpack('<fffIf', out[k * step:(k + 1) * step]) for k in range(2)]
        np.testing.assert_allclose(rows[0][:3], (-21.0, -24.0, 0.5), atol=1e-5)
        np.testing.assert_allclose(rows[1][:3], (-20.0, -27.0, -1.0), atol=1e-5)
        self.assertEqual([r[3] for r in rows], [0xDEADBEEF] * 2)   # padding bytes untouched
        self.assertEqual([r[4] for r in rows], [7.0, 9.0])
        self.assertEqual(m.cloud_to_shared(b'', step, (0, 4, 8), self.spawn), b'')

    def test_cloud_height(self):
        """An ANYmal D: its LiDAR 0.45 m above the model origin, 1.04 m above the ground. The ground it stands on
        (own z = 0.45 - 1.04) is z = 0 of the shared frame; intensity (the terrain maps' height above ground) stays."""
        fields = [Field('x', 0, 7), Field('y', 4, 7), Field('z', 8, 7), Field('intensity', 12, 7)]
        data = struct.pack('<ffff', 0.0, 0.0, 0.45 - 1.04, 0.2) + struct.pack('<ffff', 1.0, 0.0, 0.45, 0.0)
        out = m.cloud_to_shared(data, 16, m.cloud_xyz_offsets(fields), self.spawn, dz=1.04 - 0.45)
        rows = [struct.unpack('<ffff', out[k * 16:(k + 1) * 16]) for k in range(2)]
        np.testing.assert_allclose([r[2] for r in rows], (0.0, 1.04), atol=1e-6)
        np.testing.assert_allclose([r[3] for r in rows], (0.2, 0.0), atol=1e-6)

    def test_ground_under_the_start_point(self):
        """A scene without heights is level (0.0, as before there were any). A scene with heights gives the robot's own, and
        nothing for a robot it does not name or for another start point: then the node stops the run."""
        heights = {'mine': {'robot1': [6.0, 1.0, -0.734], 'robot2': [140.0, 3.0, 0.739]}}
        for scene in ('campus', 'indoor', 'tunnel', ''):
            self.assertEqual(m.ground_under_start(heights, scene, 'robot1', (6.0, 1.0, 0.0)), 0.0, scene)
        self.assertEqual(m.ground_under_start({}, 'mine', 'robot1', (6.0, 1.0, 0.0)), 0.0)
        self.assertEqual(m.ground_under_start(None, 'mine', 'robot1', (6.0, 1.0, 0.0)), 0.0)
        self.assertEqual(m.ground_under_start(heights, 'mine', 'robot1', (6.0, 1.05, 0.0)), -0.734)
        self.assertEqual(m.ground_under_start(heights, 'mine', 'robot2', (140.0, 3.0, math.pi)), 0.739)
        self.assertIsNone(m.ground_under_start(heights, 'mine', 'robot2', (138.0, 3.0, math.pi)))
        self.assertIsNone(m.ground_under_start(heights, 'mine', 'robot4', (6.0, 1.0, 0.0)))
        self.assertIsNone(m.ground_under_start({'mine': {'robot1': [6.0, 1.0]}}, 'mine', 'robot1', (6.0, 1.0, 0.0)))

    def test_cloud_without_float_xyz_is_refused(self):
        self.assertIsNone(m.cloud_xyz_offsets([Field('x', 0, 8), Field('y', 8, 8), Field('z', 16, 8)]))
        self.assertIsNone(m.cloud_xyz_offsets([Field('x', 0, 7), Field('y', 4, 7)]))

    def test_range_is_the_relays(self):
        self.assertAlmostEqual(m.free_space_range_m(2.412e9, 12.0, -70.0), 124.518, places=3)   # the relay's log line

    def test_numbers_of_a_setting(self):
        self.assertEqual(m.numbers('72.6,-181.1,0.0', 3), (72.6, -181.1, 0.0))
        self.assertEqual(m.numbers(' 6 , 43 , 3.141592653589793 ', 3), (6.0, 43.0, 3.141592653589793))
        for bad in ('', ',,', '1,2', '1,2,3,4', '1,2,x', '1,2,nan', '1,2,inf'):
            self.assertIsNone(m.numbers(bad, 3), bad)

    def test_grid_must_hold_the_place_without_a_fence(self):
        # upstream's indoor.yaml and tunnel.yaml: 121 x 121 cells of 50 x 0.6 / 5 = 6 m, 357 m from the middle
        def corners(x0, y0, x1, y1):
            return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
        self.assertTrue(m.grid_holds(corners(-22.0, -234.8, 230.4, 92.5), (0.0, 0.0), (121, 121), 6.0))    # the tunnel's mesh
        self.assertTrue(m.grid_holds(corners(-2.1, -29.2, 127.7, 70.2), (0.0, 0.0), (121, 121), 6.0))      # the indoor's
        # the two robots' GBPlanner boxes in the tunnel (half side 325 m about each start) fit about no middle
        box = corners(-252.4, -506.1, 538.6, 244.9)
        for middle in ((0.0, 0.0), (143.1, -130.6), (72.6, -181.1), (213.6, -80.1)):
            self.assertFalse(m.grid_holds(box, middle, (121, 121), 6.0), middle)

    def test_grid_must_hold_the_fence(self):
        fence = [(-209, -171), (122, -63), (122, 140), (-209, 140)]
        self.assertTrue(m.grid_holds(fence, (0.0, 0.0), (121, 121), 9.6))
        self.assertFalse(m.grid_holds(fence, (0.0, 0.0), (41, 41), 9.6))     # 197 m half width - one cell < 209 m
        self.assertFalse(m.grid_holds(fence, (500.0, 0.0), (121, 121), 9.6))


if __name__ == '__main__':
    unittest.main()
