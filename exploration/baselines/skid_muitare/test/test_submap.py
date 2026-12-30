#!/usr/bin/env python3
"""The server's sub-map and plan without ROS: two robots with grids turned against each other, roadmaps that meet at
one place, a third robot without a roadmap.
- A is given a cell only B has seen: its route goes over the joined roadmap (one join edge), and B is told that
  cell is not its own.
- Every exploring subspace is on exactly one member's route or named unreachable: none is lost between the lattices.
- One member's coverage counts for the other.
- A cell around a robot whose local planner has it is on nobody's route; the teammate that also holds it is told it
  is not its own and does not go home while the first still has it.
- exact() against all orders on small random cases."""
import itertools
import math
import os
import random
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', 'src'))
from skid_muitare import plan, submap as sm  # noqa: E402

TB = sm.planar(30.0, 5.0, 0.5, 0.2)          # B's frame in the sub-map's (= A's): turned by 0.5 rad
IB = sm.inverse(TB)


def b(p):
    """A point given in the sub-map frame, in B's own frame."""
    return sm.transform(IB, p)


def team(third=True, b_near_a=True):
    a_nodes = [(float(x), 0.0, 0.0) for x in range(21)]
    b_points = [(20.5 + i, 0.3, 0.2) for i in range(30)] if b_near_a else [(40.5 + i, 0.3, 0.2) for i in range(10)]
    A = sm.Member('robot1', sm.planar(0, 0, 0), (0.0, 0.0, 0.0),
                  {100: ((4.8, 0.0, 0.0), (5.0, 0.0, 0.0), sm.COVERED), 101: ((14.4, 0.0, 0.0), (14.0, 0.0, 0.0), sm.EXPLORING)},
                  a_nodes, [(i, i + 1) for i in range(20)])
    B = sm.Member('robot2', TB, b((48.0, 0.3, 0.2)),
                  {7: (b((45.0, 2.0, 0.2)), b((45.5, 0.3, 0.2)), sm.EXPLORING),      # only B has seen it, near B
                   8: (b((22.0, 1.0, 0.2)), b((22.5, 0.3, 0.2)), sm.EXPLORING),      # only B has seen it, nearer A
                   9: (b((13.0, 1.0, 0.2)), None, sm.EXPLORING),                     # the subspace of A's 101
                   6: (b((4.0, 1.0, 0.2)), None, sm.EXPLORING)},                     # the subspace A has covered
                  [b(p) for p in b_points], [(i, i + 1) for i in range(len(b_points) - 1)])
    members = [A, B]
    if third:
        members.append(sm.Member('robot3', sm.planar(0, 60, 0), (0.0, 0.0, 0.0), {1: ((3.0, 3.0, 0.0), (3.0, 2.0, 0.0), sm.EXPLORING)}, [], []))
    return sm.Submap(members, 9.6, 3.0)


class Team(unittest.TestCase):
    def test_a_is_given_a_cell_only_b_has_seen(self):
        s = team()
        p = s.problem()
        self.assertEqual(p['starts'], ['robot1', 'robot2'])
        self.assertEqual(len(s.join_edges), 1)
        routes = plan.exact(p['matrix'], 2)
        told, stats = plan.tell(s, p, routes)
        key8 = s.key((22.0, 1.0, 0.2))
        self.assertIn(key8, told['robot1']['cells'])                       # the cell only B has seen is A's
        self.assertNotIn(key8, told['robot2']['cells'])
        self.assertEqual(stats['join_edges_used'], 1)                      # A's way crosses to B's roadmap once
        self.assertAlmostEqual(stats['join_edge_positions'][0][0], 20.25, places=2)
        end, is_cell = told['robot1']['route'][-1]
        self.assertTrue(is_cell)
        self.assertLess(math.dist(end, (22.5, 0.3, 0.2)), 1e-6)            # A's frame is the sub-map's
        self.assertEqual([c for _, c in told['robot1']['route']].count(True), 2)
        # B is told: its cells 8 and 9 (given to A) and 6 (covered by A) are not its own; 7 is
        listed = sorted(told['robot2']['not_mine'])
        self.assertEqual(listed, sorted(s.members[1].cells[i][0] for i in (6, 8, 9)))
        self.assertEqual(told['robot1']['not_mine'], [])
        # B's route is in B's own frame
        self.assertLess(math.dist(sm.transform(TB, told['robot2']['route'][-1][0]), (45.5, 0.3, 0.2)), 1e-6)
        self.assertTrue(told['robot1']['hold'] and told['robot2']['hold'])

    def test_no_cell_is_lost_between_the_lattices(self):
        for near in (True, False):
            s = team(b_near_a=near)
            p = s.problem()
            routes = plan.exact(p['matrix'], len(p['starts']))
            told, _ = plan.tell(s, p, routes)
            on_routes = [k for m in told.values() for k in m['cells']]
            self.assertEqual(len(on_routes), len(set(on_routes)))                               # on one route only
            self.assertEqual(sorted(on_routes + [u.key for u in p['unreachable']]), sorted(x.key for x in s.exploring()))
            self.assertEqual([u.key for u in p['unreachable']], [s.key((3.0, 63.0, 0.0))])      # robot3's: it has no roadmap
            self.assertEqual(told['robot3']['route'], [])
        # the roadmaps do not meet: every member keeps what it alone can reach, and nobody is sent over a gap
        s = team(b_near_a=False)
        self.assertEqual(s.join_edges, [])
        p = s.problem(); told, stats = plan.tell(s, p, plan.exact(p['matrix'], 2))
        self.assertEqual(stats['join_edges_used'], 0)
        self.assertEqual(told['robot1']['cells'], [s.key((14.4, 0.0, 0.0))])
        self.assertEqual(sorted(told['robot2']['cells']), sorted([s.key((45.0, 2.0, 0.2)), s.key((22.0, 1.0, 0.2))]))   # both B's own
        self.assertTrue(math.isfinite(stats['longest_m']))

    def test_coverage_of_one_member_counts_for_all(self):
        s = team(third=False)
        covered = s.subspaces[s.key((4.8, 0.0, 0.0))]
        self.assertEqual(sorted(covered.reports), ['robot1', 'robot2'])     # B's cell 6 fell into A's covered cell
        self.assertEqual(covered.status, sm.COVERED)
        self.assertNotIn(covered.key, [x.key for x in s.exploring()])
        self.assertEqual(len(s.exploring()), 3)                             # A's 101 with B's 9, B's 7, B's 8

    def test_a_member_left_without_a_cell_waits(self):
        s = team()
        p = s.problem()
        told, _ = plan.tell(s, p, [[], [2, 3, 4]])                          # Eq. 4 gave everything to B
        self.assertEqual(told['robot1']['route'], [])
        self.assertEqual(told['robot1']['not_mine'], [s.members[0].cells[101][0]])   # its exploring cell is B's now
        self.assertTrue(told['robot1']['hold'])                             # and it does not go home
        # robot3 has no roadmap: no route; its one cell is on nobody's route and stays its own
        self.assertEqual((told['robot3']['route'], told['robot3']['not_mine']), ([], []))

    def test_a_cell_the_local_planner_of_one_robot_has(self):
        s = team(third=False)
        b_member = s.members[1]
        centre, connection, _ = b_member.cells[7]
        b_member.cells[7] = (centre, connection, sm.LOCAL)                 # the cell near B: B stands in it, with viewpoints
        s = sm.Submap(s.members, 9.6, 3.0)
        key7 = s.key((45.0, 2.0, 0.2))
        self.assertEqual(s.subspaces[key7].local, ['robot2'])
        p = s.problem()
        self.assertNotIn(key7, [t.key for t in p['targets']])              # on nobody's route
        self.assertNotIn(key7, [t.key for t in p['unreachable']])
        told, _ = plan.tell(s, p, plan.exact(p['matrix'], 2))
        self.assertNotIn(b_member.cells[7][0], told['robot2']['not_mine'])  # B's own: its local planner covers it
        # A holds the same place as exploring from afar: it is B's, and A stays while B has it
        a = s.members[0]
        a.cells = {100: a.cells[100], 55: ((45.0, 2.0, 0.0), (20.0, 0.0, 0.0), sm.EXPLORING)}
        b_member.cells = {7: b_member.cells[7]}
        s = sm.Submap(s.members, 9.6, 3.0)
        p = s.problem()
        self.assertEqual(p['targets'], [])
        told, _ = plan.tell(s, p, plan.exact(p['matrix'], 2) or [[], []])
        self.assertEqual(told['robot1']['not_mine'], [(45.0, 2.0, 0.0)])
        self.assertTrue(told['robot1']['hold'])                            # B's local planner still has a cell
        self.assertFalse(told['robot2']['hold'])                           # B itself is not held by its own local cells
        self.assertEqual(told['robot2']['not_mine'], [])
        self.assertEqual(told['robot1']['route'], [])

    def test_a_member_not_heard(self):
        s = team(third=False)
        s.members[1].heard = False
        p = s.problem()
        self.assertEqual(p['starts'], ['robot1'])
        told, _ = plan.tell(s, p, plan.exact(p['matrix'], 1))
        self.assertEqual(sorted(told), ['robot1'])                          # B is told nothing
        self.assertEqual(len(told['robot1']['cells']), 3)                   # what B last told stays in the sub-map

    def test_lengths_in_c_as_in_python(self):
        s = team()
        sources = list(range(0, len(s.node_xyz), 7))
        for (la, ba), (lb, bb) in zip(s.shortest_many(sources), s.shortest_many(sources, fast=False)):
            self.assertEqual([round(v, 6) for v in la], [round(v, 6) for v in lb])
            for i in range(len(ba)):                                        # a predecessor of the same length
                if ba[i] != bb[i]:
                    self.assertAlmostEqual(la[ba[i]] + math.dist(s.node_xyz[ba[i]], s.node_xyz[i]), la[i], places=6)


class Exact(unittest.TestCase):
    def test_against_all_orders(self):
        rng = random.Random(7)
        for case in range(40):
            k, n = rng.choice((2, 3)), rng.randint(1, 5)
            pts = [(rng.uniform(0, 50), rng.uniform(0, 50)) for _ in range(k + n)]
            m = [[math.dist(a, c) for c in pts] for a in pts]
            best = None
            for owners in itertools.product(range(k), repeat=n):
                for perm in itertools.permutations(range(k, k + n)):
                    routes = [[t for t in perm if owners[t - k] == v] for v in range(k)]
                    c = plan.cost(m, routes)
                    best = c if best is None or c < best else best
            got = plan.cost(m, plan.exact(m, k))
            self.assertAlmostEqual(got[0], best[0], places=6, msg=str(case))
            self.assertAlmostEqual(got[1], best[1], places=6, msg=str(case))

    def test_a_target_nobody_reaches(self):
        self.assertIsNone(plan.exact([[0, math.inf], [math.inf, 0]], 1))

    def test_a_target_one_start_must_not_have(self):
        """Not in the paper: a subspace blocked for a robot is on no route of that robot, also not behind another
        target (the way from the start alone being closed would leave that open)."""
        # start 0 stands beside targets 2 and 3, start 1 far away
        pts = [(0.0, 0.0), (100.0, 0.0), (5.0, 0.0), (10.0, 0.0)]
        m = [[math.dist(a, c) for c in pts] for a in pts]
        self.assertEqual(plan.exact(m, 2), [[2, 3], []])
        m[0][3] = math.inf
        self.assertEqual(plan.exact(m, 2), [[2, 3], []])                    # the closed way alone: still behind target 2
        self.assertEqual(plan.exact(m, 2, [(0, 3)]), [[2], [3]])


if __name__ == '__main__':
    unittest.main()
