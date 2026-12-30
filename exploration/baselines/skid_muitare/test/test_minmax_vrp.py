#!/usr/bin/env python3
"""The or-tools program against the exact routes on small cases (2 and 3 robots, up to 7 targets), a way that does not
exist, and several problems through one process."""
import math
import os
import random
import subprocess
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', 'src'))
from skid_muitare import plan, solver  # noqa: E402


def program():
    found = os.environ.get('MUITARE_MINMAX_VRP') or subprocess.run(
        ['catkin_find', '--first-only', 'skid_muitare', 'minmax_vrp'], capture_output=True, text=True).stdout.strip()
    assert found and os.path.exists(found), 'minmax_vrp is not built'
    return found


class OrTools(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.vrp = solver.MinMaxVrp(program())

    @classmethod
    def tearDownClass(cls):
        cls.vrp.close()

    def test_longest_route_against_the_exact_one(self):
        """A heuristic with a time limit: every cell is on one route, no route set is shorter than the exact one, and
        on these 60 small problems at most 6 are longer than it, none by more than a quarter."""
        rng = random.Random(11)
        worse = []
        for case in range(60):
            k, n = rng.choice((2, 3)), rng.randint(1, 7)
            pts = [(rng.uniform(0, 100), rng.uniform(0, 100)) for _ in range(k + n)]
            m = [[math.dist(a, b) for b in pts] for a in pts]
            routes = self.vrp.solve(m, k)
            self.assertEqual(sorted(t for r in routes for t in r), list(range(k, k + n)), case)   # every target once
            got, best = plan.cost(m, routes), plan.cost(m, plan.exact(m, k))
            self.assertGreaterEqual(got[0], best[0] - 0.2 * (n + 1))                              # (rounding to 0.1 m per leg)
            if got[0] > best[0] + 0.2 * (n + 1):
                worse.append((case, k, n, round(got[0], 1), round(best[0], 1)))
        print('longer than the exact routes: %d of 60 %s' % (len(worse), worse))
        self.assertLessEqual(len(worse), 6)
        self.assertEqual([w for w in worse if w[3] > 1.25 * w[4]], [])

    def test_no_way_is_not_taken(self):
        inf = math.inf
        # robot 0 reaches target 2 only, robot 1 reaches target 3 only; 2 and 3 are not connected
        m = [[0, inf, 5, inf], [inf, 0, inf, 7], [5, inf, 0, inf], [inf, 7, inf, 0]]
        self.assertEqual(self.vrp.solve(m, 2), [[2], [3]])
        # a target nobody reaches: no routes
        self.assertIsNone(self.vrp.solve([[0, inf], [inf, 0]], 1))
        # and the process answers the next problem
        self.assertEqual(self.vrp.solve([[0, 3], [3, 0]], 1), [[1]])
        self.assertEqual(self.vrp.solve([[0, 9], [9, 0]], 2), [[], []])

    def test_a_target_one_robot_must_not_have(self):
        """Not in the paper: a subspace blocked for a robot is on no route of that robot, also not behind another
        target; the routes are the exact ones under the same rule."""
        pts = [(0.0, 0.0), (100.0, 0.0), (5.0, 0.0), (10.0, 0.0)]
        m = [[math.dist(a, c) for c in pts] for a in pts]
        self.assertEqual(self.vrp.solve(m, 2), [[2, 3], []])
        m[0][3] = math.inf
        self.assertEqual(self.vrp.solve(m, 2, [(0, 3)]), [[2], [3]])
        rng = random.Random(29)
        for case in range(30):
            k, n = 2, rng.randint(2, 6)
            pts = [(rng.uniform(0, 100), rng.uniform(0, 100)) for _ in range(k + n)]
            m = [[math.dist(a, c) for c in pts] for a in pts]
            pairs = [(rng.randrange(k), k + i) for i in rng.sample(range(n), rng.randint(1, 2))]
            for robot, node in pairs:
                m[robot][node] = math.inf
            routes = self.vrp.solve(m, k, pairs)
            self.assertEqual(sorted(t for r in routes for t in r), list(range(k, k + n)), case)
            for robot, node in pairs:
                self.assertNotIn(node, routes[robot], case)
            got, best = plan.cost(m, routes), plan.cost(m, plan.exact(m, k, pairs))
            self.assertGreaterEqual(got[0], best[0] - 0.2 * (n + 1), case)
            self.assertLessEqual(got[0], 1.25 * best[0] + 0.2 * (n + 1), case)
        # a pair outside the problem: no routes, and the process answers the next problem
        self.assertIsNone(self.vrp.solve([[0, 3], [3, 0]], 1, [(4, 1)]))
        self.assertEqual(self.vrp.solve([[0, 3], [3, 0]], 1), [[1]])

    def test_a_program_that_is_not_there(self):
        gone = solver.MinMaxVrp('/nonexistent/minmax_vrp')
        self.assertIsNone(gone.solve([[0, 3], [3, 0]], 1))
        self.assertEqual(gone.failures, 1)


if __name__ == '__main__':
    unittest.main()
