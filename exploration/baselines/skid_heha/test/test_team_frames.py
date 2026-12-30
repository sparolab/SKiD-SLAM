#!/usr/bin/env python3
import math
import os
import sys
import unittest

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'scripts'))
import team_frames  # noqa: E402


def pose(yaw, x, y, z=0.0):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]]), np.array([x, y, z])


class TestTeamFrame(unittest.TestCase):
    def setUp(self):
        # world poses of the three maps
        self.world = {'robot1': pose(0.3, 5.0, -45.0), 'robot2': pose(-0.2, -20.0, -27.0, 0.1),
                      'robot3': pose(1.0, -22.0, -4.5, 1.2)}

    def rel(self, a, b):
        """T_a_from_b"""
        return team_frames.compose(team_frames.inverse(self.world[a]), self.world[b])

    def test_not_aligned_with_the_server(self):
        self.assertEqual(team_frames.in_team_frame('robot2', 'robot1', {}), {})
        self.assertEqual(team_frames.in_team_frame('robot2', 'robot1', {'robot3': self.rel('robot2', 'robot3')}), {})

    def test_server_is_always_in_its_own_frame(self):
        got = team_frames.in_team_frame('robot1', 'robot1', {})
        np.testing.assert_allclose(got['robot1'][0], np.eye(3))
        np.testing.assert_allclose(got['robot1'][1], np.zeros(3))
        got = team_frames.in_team_frame('robot1', 'robot1', {'robot2': self.rel('robot1', 'robot2')})
        np.testing.assert_allclose(got['robot2'][1], self.rel('robot1', 'robot2')[1])

    def test_robot_and_its_mates_in_the_servers_frame(self):
        state = {'robot2': pose(0.0, 0.0, 0.0), 'robot1': self.rel('robot2', 'robot1'),
                 'robot3': self.rel('robot2', 'robot3')}
        got = team_frames.in_team_frame('robot2', 'robot1', state)
        self.assertEqual(sorted(got), ['robot1', 'robot2', 'robot3'])
        for name in got:
            want = self.rel('robot1', name)
            np.testing.assert_allclose(got[name][0], want[0], atol=1e-12)
            np.testing.assert_allclose(got[name][1], want[1], atol=1e-12)
        # a point of robot2's map lands on the same world point through the team frame
        p = np.array([3.0, -1.0, 0.5])
        via_team = self.world['robot1'][0] @ (got['robot2'][0] @ p + got['robot2'][1]) + self.world['robot1'][1]
        np.testing.assert_allclose(via_team, self.world['robot2'][0] @ p + self.world['robot2'][1], atol=1e-12)


if __name__ == '__main__':
    unittest.main()
