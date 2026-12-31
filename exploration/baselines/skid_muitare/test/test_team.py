#!/usr/bin/env python3
"""The server's team without ROS: nothing before a merge, sub-maps through a chain of merges, a member that falls
silent, a solver without an answer, and the robot's side (roadmap from the edge marker, cells from the clouds)."""
import math
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', 'src'))
from skid_muitare import agent, plan, submap as sm, team  # noqa: E402

TB = sm.planar(30.0, 5.0, 0.5, 0.2)
IB = sm.inverse(TB)


def b(p):
    return sm.transform(IB, p)


def exact(matrix, k, forbidden=()):
    return plan.exact(matrix, k, forbidden)


def give(t, now, robots=('robot1', 'robot2'), blocked=None):
    blocked = blocked or {}
    if 'robot1' in robots:
        t.state('robot1', now, (0, 0, 0), {100: ((4.8, 0, 0), None, sm.COVERED), 101: ((14.4, 0, 0), (14.0, 0, 0), sm.EXPLORING)}, 9.6, 3.0,
                ([(float(x), 0.0, 0.0) for x in range(21)], [(i, i + 1) for i in range(20)]), blocked.get('robot1', ()))
    if 'robot2' in robots:
        pts = [(20.5 + i, 0.3, 0.2) for i in range(30)]
        t.state('robot2', now, b((48.0, 0.3, 0.2)), {7: (b((45.0, 2.0, 0.2)), b((45.5, 0.3, 0.2)), sm.EXPLORING),
                                                      8: (b((22.0, 1.0, 0.2)), b((22.5, 0.3, 0.2)), sm.EXPLORING)}, 9.6, 3.0,
                ([b(p) for p in pts], [(i, i + 1) for i in range(29)]), blocked.get('robot2', ()))


def disc(centre, number, radius=1.5, sides=12):
    """One disc of the environment's adapter as it writes it for TARE (art_nav_core.BlockedGoals.polygon)."""
    r = radius / math.cos(math.pi / sides)
    return [(centre[0] + r * math.cos(2.0 * math.pi * k / sides), centre[1] + r * math.sin(2.0 * math.pi * k / sides), float(number))
            for k in range(sides)]


class Server(unittest.TestCase):
    def test_nothing_before_a_merge(self):
        t = team.Team(['robot1', 'robot2'], exact)
        give(t, 10.0)
        self.assertEqual(t.step(10.5), ({}, []))

    def test_after_a_merge(self):
        t = team.Team(['robot1', 'robot2'], exact)
        give(t, 10.0)
        t.merge('robot1', 'robot2', TB)
        told, records = t.step(10.5)
        self.assertEqual(sorted(told), ['robot1', 'robot2'])
        r = records[0]
        self.assertEqual((r['members'], r['heard'], r['planned'], r['routes_found']), (['robot1', 'robot2'], ['robot1', 'robot2'], True, True))
        self.assertEqual((r['exploring'], r['targets'], r['unreachable'], r['join_edges'], r['join_edges_used']), (3, 3, 0, 1, 1))
        self.assertEqual(r['cells'], {'robot1': 2, 'robot2': 1})
        self.assertEqual(r['owner_changes'], 0)
        # the merge given the other way round is the same sub-map
        u = team.Team(['robot1', 'robot2'], exact)
        give(u, 10.0)
        u.merge('robot2', 'robot1', IB)
        again, _ = u.step(10.5)
        for name in told:
            self.assertEqual(told[name]['cells'], again[name]['cells'])
            for (p, c), (q, d) in zip(told[name]['route'], again[name]['route']):
                self.assertLess(math.dist(p, q), 1e-6)
                self.assertEqual(c, d)

    def test_a_chain_of_merges_is_one_submap(self):
        t = team.Team(['robot1', 'robot2', 'robot3'], exact)
        t.merge('robot2', 'robot3', sm.planar(1, 2, 0.3))
        t.merge('robot2', 'robot1', IB)
        (robots, frames), = t.submaps()
        self.assertEqual(robots, ['robot1', 'robot2', 'robot3'])
        want = sm.compose(TB, sm.planar(1, 2, 0.3))                      # robot3 -> robot2 -> robot1
        for i in range(3):
            for j in range(4):
                self.assertAlmostEqual(frames['robot3'][i][j], want[i][j], places=9)

    def test_a_member_that_falls_silent(self):
        t = team.Team(['robot1', 'robot2'], exact, hold_s=10.0)
        give(t, 10.0)
        t.merge('robot1', 'robot2', TB)
        give(t, 25.0, robots=('robot1',))
        told, records = t.step(25.5)                                    # robot2 last heard 15.5 s ago
        self.assertEqual(sorted(told), ['robot1'])
        self.assertEqual(records[0]['heard'], ['robot1'])
        self.assertEqual(records[0]['cells'], {'robot1': 3})            # what robot2 last told is still to explore
        told, records = t.step(40.0)                                    # now nobody is heard
        self.assertEqual((told, records[0]['planned']), ({}, False))

    def test_a_solver_without_an_answer(self):
        t = team.Team(['robot1', 'robot2'], lambda m, k, f: None)
        give(t, 10.0)
        t.merge('robot1', 'robot2', TB)
        told, records = t.step(10.5)
        self.assertFalse(records[0]['routes_found'])
        self.assertEqual([told[r]['route'] for r in ('robot1', 'robot2')], [[], []])
        self.assertEqual(told['robot1']['not_mine'], [])                # nobody is given anything: each keeps its own

    def test_the_owner_changes_are_counted(self):
        answers = [[[2, 3], [4]], [[2], [4, 3]]]
        t = team.Team(['robot1', 'robot2'], lambda m, k, f: answers.pop(0))
        give(t, 10.0)
        t.merge('robot1', 'robot2', TB)
        self.assertEqual(t.step(10.5)[1][0]['owner_changes'], 0)
        self.assertEqual(t.step(11.5)[1][0]['owner_changes'], 1)


class Blocked(unittest.TestCase):
    """Not in the paper: a cell of a route that a robot's own navigation gave up on."""

    def test_a_cell_blocked_for_one_robot_goes_to_the_other(self):
        t = team.Team(['robot1', 'robot2'], exact)
        give(t, 10.0)
        t.merge('robot1', 'robot2', TB)
        told, records = t.step(10.5)
        self.assertEqual(records[0]['cells'], {'robot1': 2, 'robot2': 1})
        cell, centre = told['robot2']['cells'][0], told['robot2']['cell_centres'][0]
        self.assertLess(math.dist(sm.transform(TB, centre), (43.2, 0.0, 0.0)), 1e-6)      # the subspace's centre, own frame
        give(t, 11.0, blocked={'robot2': [centre]})
        told, records = t.step(11.5)
        r = records[0]
        self.assertEqual((r['cells'], r['targets'], r['unreachable'], r['blocked_out']), ({'robot1': 3, 'robot2': 0}, 3, 0, 0))
        self.assertEqual(r['blocked'], {'robot2': [[43.2, 0.0, 0.0]]})
        self.assertIn(cell, told['robot1']['cells'])
        self.assertEqual(told['robot2']['route'], [])
        # robot2's own planner leaves the cell too: it is in its list, and the robot waits for the team (hold)
        self.assertTrue(any(math.dist(p, b((45.0, 2.0, 0.2))) < 1e-6 for p in told['robot2']['not_mine']))
        self.assertTrue(told['robot2']['hold'])

    def test_blocked_for_both_is_unreachable_and_holds_nobody(self):
        t = team.Team(['robot1', 'robot2'], exact)

        def only_one(blocked):
            t.state('robot1', 20.0, (0, 0, 0), {100: ((4.8, 0, 0), None, sm.COVERED)}, 9.6, 3.0,
                    ([(float(x), 0.0, 0.0) for x in range(21)], [(i, i + 1) for i in range(20)]), blocked.get('robot1', ()))
            pts = [(20.5 + i, 0.3, 0.2) for i in range(30)]
            t.state('robot2', 20.0, b((48.0, 0.3, 0.2)), {7: (b((45.0, 2.0, 0.2)), b((45.5, 0.3, 0.2)), sm.EXPLORING)}, 9.6, 3.0,
                    ([b(p) for p in pts], [(i, i + 1) for i in range(29)]), blocked.get('robot2', ()))
        only_one({})
        t.merge('robot1', 'robot2', TB)
        told, records = t.step(20.5)
        self.assertEqual((records[0]['cells'], told['robot1']['hold'], told['robot2']['hold']), ({'robot1': 0, 'robot2': 1}, True, True))
        centre2 = told['robot2']['cell_centres'][0]
        only_one({'robot2': [centre2]})
        told, records = t.step(21.5)
        self.assertEqual(records[0]['cells'], {'robot1': 1, 'robot2': 0})                 # the other robot has a way to it
        centre1 = told['robot1']['cell_centres'][0]
        self.assertLess(math.dist(centre1, sm.transform(TB, centre2)), 1e-6)              # the same subspace, each in its frame
        only_one({'robot1': [centre1], 'robot2': [centre2]})
        told, records = t.step(22.5)
        r = records[0]
        self.assertEqual((r['targets'], r['unreachable'], r['blocked_out'], r['routes_found']), (0, 1, 1, True))
        for name in ('robot1', 'robot2'):
            self.assertEqual((told[name]['route'], told[name]['hold']), ([], False), name)
        # and robot2, whose own cell it is, has it in its list: its own planner does not tour it either and can end
        self.assertEqual(len(told['robot2']['not_mine']), 1)

    def test_two_discs_then_unreachable_inside_the_second(self):
        """A recorded sequence of the ANYmal in a 600 s start: the adapter blocked two goals (404.0 s, 424.4 s), then held UNREACHABLE for 183 s
        on a goal 0.32 m from the second disc's centre without a further act. The server must learn of each of the
        three, and the robot must be given another cell or be released."""
        t = team.Team(['robot1', 'robot2'], exact)
        pts = [(20.5 + i, 0.3, 0.2) for i in range(30)]
        # robot2 stands at the near end of its three cells: the route's first cell is the one beside it
        mine = {7: (b((45.0, 2.0, 0.2)), b((45.5, 0.3, 0.2)), sm.EXPLORING), 8: (b((22.0, 1.0, 0.2)), b((22.5, 0.3, 0.2)), sm.EXPLORING),
                9: (b((34.0, 1.0, 0.2)), b((34.5, 0.3, 0.2)), sm.EXPLORING)}
        helper = agent.Blocked(9.6, 3.0, hold_s=10.0)

        def cycle(now):
            t.state('robot1', now, (0, 0, 0), {100: ((4.8, 0, 0), None, sm.COVERED)}, 9.6, 3.0,
                    ([(float(x), 0.0, 0.0) for x in range(21)], [(i, i + 1) for i in range(20)]))
            t.state('robot2', now, b((21.0, 0.3, 0.2)), mine, 9.6, 3.0, ([b(p) for p in pts], [(i, i + 1) for i in range(29)]),
                    list(helper.cells))
            told, records = t.step(now + 0.5)
            entry = told['robot2']
            helper.plan(now + 0.5, agent.first_cell([c for _, c in entry['route']], entry['cell_centres']))
            return told, records[0]
        t.merge('robot1', 'robot2', TB)
        told, r = cycle(400.0)
        self.assertEqual((r['cells'], r['targets']), ({'robot1': 0, 'robot2': 3}, 3))
        first, gone = helper.cell, [told['robot2']['cells'][0]]
        # 404.0 s: a new disc round goal 241
        acts = helper.nogo(404.0 - 3.0, disc((11.09, 0.29), 0))
        self.assertEqual([(a['event'], a['new'], a['why_not']) for a in acts], [('disc', True, '')])
        told, r = cycle(402.0)
        self.assertEqual((r['cells'], len(r['blocked']['robot2'])), ({'robot1': 1, 'robot2': 2}, 1))
        self.assertIn(gone[0], told['robot1']['cells'])                     # the other robot has it now
        second = helper.cell
        self.assertFalse(helper.same(first, second))
        gone.append(told['robot2']['cells'][0])
        # 424.4 s: a second disc round goal 245; the adapter's message holds both
        acts = helper.nogo(402.6, disc((11.09, 0.29), 0) + disc((11.62, -3.14), 1))
        self.assertEqual([(a['event'], a['new']) for a in acts], [('disc', True)])
        told, r = cycle(403.0)
        self.assertEqual((r['cells'], len(r['blocked']['robot2'])), ({'robot1': 2, 'robot2': 1}, 2))
        self.assertEqual((r['cells']['robot2'], [k for k in gone if k in told['robot2']['cells']]), (1, []))
        third = helper.cell
        # goal 246, 0.32 m from the second centre: the state stays UNREACHABLE, no new disc. Not before the planner
        # has given two waypoints on the new route
        self.assertIsNone(helper.status(403.6, 'UNREACHABLE', (11.90, -3.30)))
        helper.on_waypoint((11.90, -3.30))
        self.assertIsNone(helper.status(403.7, 'UNREACHABLE', (11.90, -3.30)))
        helper.on_waypoint((11.90, -3.30))
        act = helper.status(403.8, 'UNREACHABLE', (11.90, -3.30))
        self.assertEqual((act['event'], act['new'], act['why_not'], act['disc'][:2]), ('goal_in_disc', True, '', [11.62, -3.14]))
        self.assertTrue(helper.same(tuple(act['cell_blocked']), third))
        self.assertIsNone(helper.status(403.9, 'UNREACHABLE', (11.90, -3.30)))             # once per cell
        told, r = cycle(404.0)
        # the server has heard of all three; the other robot has them, this one is left without a route and waits
        self.assertEqual((r['cells'], len(r['blocked']['robot2']), r['unreachable']), ({'robot1': 3, 'robot2': 0}, 3, 0))
        self.assertEqual((told['robot2']['route'], len(told['robot2']['not_mine'])), ([], 3))
        self.assertEqual(len(helper.cells), 3)

    def test_what_does_not_block_a_cell(self):
        cell = (10.0, 0.0, 0.0)
        two = disc((11.09, 0.29), 0) + disc((11.62, -3.14), 1)

        def ready(**kw):
            h = agent.Blocked(9.6, 3.0, hold_s=10.0, **kw)
            h.plan(100.0, cell)
            h.nogo(90.0 - 20.0, [])
            return h
        # a disc while ActiveMerge drives, without a plan in force, or with a route without a cell
        h = ready()
        self.assertEqual(h.nogo(101.0, disc((5.0, 5.0), 0), driven=True)[0]['why_not'], 'ActiveMerge drives the robot')
        h = ready()
        self.assertEqual(h.nogo(111.0, disc((5.0, 5.0), 0))[0]['why_not'], 'no plan of the server in force')
        h = agent.Blocked(9.6, 3.0, hold_s=10.0)
        h.plan(100.0, None)
        self.assertEqual(h.nogo(101.0, disc((5.0, 5.0), 0))[0]['why_not'], 'the route has no cell')
        self.assertEqual(h.cells, [])
        # switched off: told, nothing kept
        h = ready(on=False)
        self.assertEqual((h.nogo(101.0, two)[0]['why_not'], h.cells), ('switched off', []))
        # UNREACHABLE with the goal outside every disc, or the planner's waypoint already elsewhere, or another state
        h = ready()
        h.nogo(101.0, two)
        h.plan(102.0, (30.0, 0.0, 0.0))
        h.on_waypoint((11.9, -3.3)); h.on_waypoint((11.9, -3.3))
        self.assertIsNone(h.status(103.0, 'UNREACHABLE', (20.0, 20.0)))
        self.assertIsNone(h.status(103.0, 'PLANNING', (11.9, -3.3)))
        h.on_waypoint((-6.0, 2.0))
        self.assertIsNone(h.status(103.0, 'UNREACHABLE', (11.9, -3.3)))
        self.assertEqual(len(h.cells), 1)
        # the same cell is kept once; a disc the message had before is no new act
        h = ready()
        self.assertEqual(len(h.nogo(101.0, two)), 2)
        self.assertEqual((h.nogo(102.0, two), len(h.cells)), ([], 1))

    def test_the_report_of_a_run(self):
        import json
        import tempfile
        from skid_muitare import blocked_report
        with tempfile.TemporaryDirectory() as folder:
            beside = {'nav': {'state': 'UNREACHABLE', 'goal_id': 245, 'goal': [11.62, -3.14]}, 'waypoint': [11.62, -3.14],
                      'lookahead': [6.0, -1.0], 'route_head': [[5.0, -1.0, 0.0], [9.0, -2.0, 0.0]], 'nav_goal_in_disc': True}
            rows = [dict(t=424.4, event='disc', disc=[11.62, -3.14, 1.5], cell_blocked=[14.4, 0.0, 0.0], new=True, why_not='', **beside),
                    dict(t=428.2, event='goal_in_disc', disc=[11.62, -3.14, 1.5], cell_blocked=[14.4, 9.6, 0.0], new=True, why_not='', **beside),
                    dict(t=429.0, route_points=12, cells=2, **beside), dict(t=430.0, route_points=12, cells=2, nav={'state': 'FOLLOWING'}),
                    dict(t=73.0, event='disc', disc=[1.0, 1.0, 1.5], cell_blocked=None, new=False, why_not='ActiveMerge drives the robot')]
            with open(folder + '/robot2_muitare_agent.jsonl', 'w') as f:
                f.write(''.join(json.dumps(r) + '\n' for r in rows) + '{"t": 431.0, "route_po')        # the run ended in a line
            with open(folder + '/robot1_muitare_agent.jsonl', 'w') as f:
                f.write(json.dumps(dict(t=429.0, route_points=3, cells=1)) + '\n')
            with open(folder + '/muitare_server.jsonl', 'w') as f:
                f.write(json.dumps({'t': 430.0, 'planned': True, 'blocked': {'robot2': [[1, 2, 3], [4, 5, 6]]}, 'exploring': 5, 'targets': 4,
                                    'unreachable': 1, 'blocked_out': 1}) + '\n')
            s = blocked_report.summary(folder)
            self.assertEqual((s['robots']['robot2']['cells'], len(s['robots']['robot2']['verdicts']), s['robots']['robot2']['plans'],
                              s['robots']['robot2']['unreachable_plans'], s['robots']['robot2']['unreachable_in_disc_plans']), (2, 3, 2, 1, 1))
            self.assertEqual((s['robots']['robot1']['cells'], s['robots']['robot1']['verdicts']), (0, []))
            said = blocked_report.text(s)
            self.assertIn('robot2: verdicts 3 (new discs 2, UNREACHABLE with the goal inside an old disc 1), cells blocked 2', said)
            self.assertIn('424.4 s new disc, disc at 11.6, -3.1: cell at 14.4, 0.0, 0.0 blocked | navigation UNREACHABLE, goal 245', said)
            self.assertIn('no cell blocked: ActiveMerge drives the robot', said)
            self.assertIn("blocked {'robot2': 2}; exploring 5, targets 4, unreachable 1, of them with a way but blocked for all who have it 1", said)
            self.assertIn('no helper record', blocked_report.text(blocked_report.summary(folder + '/none')))

    def test_the_discs_of_the_adapters_message(self):
        found = agent.discs(disc((11.09, 0.29), 0) + disc((11.62, -3.14), 1))
        self.assertEqual([[round(v, 3) for v in d] for d in found], [[11.09, 0.29, 1.5], [11.62, -3.14, 1.5]])
        self.assertTrue(agent.inside((11.90, -3.30), found))
        self.assertFalse(agent.inside((14.0, -3.30), found))
        self.assertFalse(agent.inside(None, found))


class Robot(unittest.TestCase):
    def test_roadmap_from_the_edge_marker(self):
        nodes, edges = agent.roadmap([(0, 0, 0), (1, 0, 0), (1.0004, 0, 0), (2, 0, 0), (2, 0, 0), (0, 0, 0), (0, 0, 0), (1, 0, 0), (3, 3, 3), (3, 3, 3)])
        self.assertEqual(nodes, [(0, 0, 0), (1, 0, 0), (2, 0, 0), (3, 3, 3)])
        self.assertEqual(edges, [(0, 1), (0, 2), (1, 2)])

    def test_cells_from_the_clouds(self):
        got = agent.cells([(1, 1, 0, 5.0), (2, 2, 0, 6.0)], [(3, 3, 0, 7.0)], [(1.5, 1, 0, 5.0)])
        self.assertEqual(got, {5: ((1, 1, 0), (1.5, 1, 0), 1), 6: ((2, 2, 0), None, 1), 7: ((3, 3, 0), None, 2)})
        got = agent.cells([(1, 1, 0, 5.0), (2, 2, 0, 6.0)], [(3, 3, 0, 7.0)], [(1.5, 1, 0, 5.0)], [(1, 1, 0, 5.0)])
        self.assertEqual(got[5], ((1, 1, 0), (1.5, 1, 0), 3))                # the local planner has it
        self.assertEqual(got[6][2], 1)


class Names(unittest.TestCase):
    def test_both_sides_meet(self):
        launch = os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', 'launch', 'muitare.launch')
        sys.path.insert(0, os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', '..', '..', 'ros1', 'skid_exploration', 'test'))
        import launch_eval
        base = {'platform': 'scout', 'scenario': 'campus', 'log_dir': '/tmp', 'map_frame': 'robot1/map', 'start_topic': '/start'}
        for link in ('relay', 'ideal'):
            env = {'SKID_BASELINE_TEAM_ROBOTS': 'robot1,robot2', 'SKID_BASELINE_TEAM_LINK': link}
            for robot in ('robot1', 'robot2'):
                found = launch_eval.elements(launch, dict(base, robot=robot), env)
                nodes = {shown['name']: shown for path, shown in found if path.count('/') == 1 and path.startswith('/node[')}
                remaps = {shown['from']: shown['to'] for path, shown in found if path == '/node[muitare_agent]/remap'}
                self.assertEqual(remaps['~state'], agent.state_topic(robot, 'robot1', link, False), (link, robot))
                self.assertEqual(remaps['~plan'], agent.plan_topic(robot, 'robot1', link, False), (link, robot))
                self.assertEqual(remaps['~active'], agent.active_topic(robot, 'robot1', link, False), (link, robot))
                self.assertEqual('muitare_server' in nodes, robot == 'robot1')
                self.assertEqual('muitare_merge' in nodes, robot == 'robot1')
                self.assertEqual(nodes['tare_planner_node']['pkg'], 'tare_team')
                # TARE's waypoint reaches the robot's waypoint chain through the helper only
                params = {shown['name']: shown.get('value') for path, shown in found if path.startswith('/node[tare_planner_node]/param[')}
                self.assertEqual(params['pub_waypoint_topic_'], remaps['~explore_waypoint'])
                self.assertEqual(remaps['~waypoint'], '/%s/way_point_raw_frame_raw' % robot)
            # the server on the second robot of the team
            found = launch_eval.elements(launch, dict(base, robot='robot2'), dict(env, SKID_BASELINE_TEAM_SERVER='robot2'))
            names = {shown['name'] for path, shown in found if path.count('/') == 1 and path.startswith('/node[')}
            self.assertTrue({'muitare_server', 'muitare_merge'} <= names)
            remaps = {shown['from']: shown['to'] for path, shown in found if path == '/node[muitare_merge]/remap'}
            self.assertEqual(remaps, {'~merge': '/robot2/muitare/merge', '~own_descriptors': '/robot2/commergepp/descriptors_out',
                                      '~own_scan_request': '/robot2/skid/scan_req', '~own_scan_response': '/robot2/skid/scan_resp'})
        # the planner's environment file: the scene's name, or the one SKID_TARE_ENVIRONMENT names (the mine reads tunnel)
        for scene, more, want in (('campus', {}, 'campus'), ('indoor', {}, 'indoor'), ('mine', {'SKID_TARE_ENVIRONMENT': 'tunnel'}, 'tunnel')):
            found = launch_eval.elements(launch, dict(base, robot='robot2', scenario=scene), dict({'SKID_BASELINE_TEAM_ROBOTS': 'robot1,robot2', 'SKID_BASELINE_TEAM_LINK': 'relay'}, **more))
            files = [shown['file'] for path, shown in found if path == '/node[tare_planner_node]/rosparam' and 'file' in shown]
            self.assertEqual([os.path.basename(f) for f in files], [want + '.yaml'], (scene, files))
            self.assertTrue(all('tare_team' in f for f in files), files)
        # SKID_TARE_TERRAIN_HEIGHT: the planner's kUseTerrainHeight; no parameter = the file's
        for value, want in ((None, None), ('', None), ('true', 'true'), ('false', 'false')):
            env = dict({'SKID_BASELINE_TEAM_ROBOTS': 'robot1,robot2', 'SKID_BASELINE_TEAM_LINK': 'relay'}, **({} if value is None else {'SKID_TARE_TERRAIN_HEIGHT': value}))
            found = launch_eval.elements(launch, dict(base, robot='robot2'), env)
            params = {shown['name']: shown.get('value') for path, shown in found if path.startswith('/node[tare_planner_node]/param[')}
            self.assertEqual(params.get('kUseTerrainHeight'), want, value)
        # SKID_TARE_END: the planner's skid_exploration_end; no parameter = upstream's own lines
        for value, want in ((None, None), ('', None), ('upstream', None), ('guard', 'guard'), ('never', 'never')):
            env = dict({'SKID_BASELINE_TEAM_ROBOTS': 'robot1,robot2', 'SKID_BASELINE_TEAM_LINK': 'relay'}, **({} if value is None else {'SKID_TARE_END': value}))
            found = launch_eval.elements(launch, dict(base, robot='robot2'), env)
            params = {shown['name']: shown.get('value') for path, shown in found if path.startswith('/node[tare_planner_node]/param[')}
            self.assertEqual(params.get('skid_exploration_end'), want, value)
        # through the relay: /<a>/skid/out/<name><b> arrives as /<b>/skid/link/<a>/<name><b>
        self.assertEqual(agent.state_topic('robot2', 'robot1', 'relay', False), '/robot2/skid/out/muitare_state_to_robot1')
        self.assertEqual(agent.state_topic('robot2', 'robot1', 'relay', True), '/robot1/skid/link/robot2/muitare_state_to_robot1')
        self.assertEqual(agent.plan_topic('robot2', 'robot1', 'relay', True), '/robot1/skid/out/muitare_plan_to_robot2')
        self.assertEqual(agent.plan_topic('robot2', 'robot1', 'relay', False), '/robot2/skid/link/robot1/muitare_plan_to_robot2')
        self.assertEqual(agent.plan_topic('robot2', 'robot1', 'ideal', False), agent.plan_topic('robot2', 'robot1', 'ideal', True))
        self.assertEqual(agent.state_topic('robot2', 'robot1', 'ideal', False), agent.state_topic('robot2', 'robot1', 'ideal', True))
        self.assertEqual(agent.active_topic('robot2', 'robot1', 'relay', True), '/robot1/skid/out/muitare_active_to_robot2')
        self.assertEqual(agent.active_topic('robot2', 'robot1', 'relay', False), '/robot2/skid/link/robot1/muitare_active_to_robot2')
        self.assertEqual(agent.active_topic('robot2', 'robot1', 'ideal', False), agent.active_topic('robot2', 'robot1', 'ideal', True))
        self.assertEqual(agent.active_topic('robot1', 'robot1', 'relay', True), agent.active_topic('robot1', 'robot1', 'relay', False))

    def test_the_environments_own_records(self):
        """Keyframes and scans are the names this environment's merge nodes use (ros1/src/skidMergeNode.cpp):
        out skid/out/{keyframe, scan_req_to_<b>, scan_resp_to_<b>}, in skid/link/<mate>/{keyframe, scan_req_to_<own>, ...}."""
        # relay: the server writes and reads its own robot's side of the link
        self.assertEqual(agent.keyframe_topic('robot2', 'robot1', 'relay'), '/robot1/skid/link/robot2/keyframe')
        self.assertEqual(agent.keyframe_topic('robot1', 'robot1', 'relay'), '/robot1/skid/out/keyframe')
        self.assertEqual(agent.scan_request_topic('robot2', 'robot1', 'relay'), '/robot1/skid/out/scan_req_to_robot2')
        self.assertEqual(agent.scan_response_topic('robot2', 'robot1', 'relay'), '/robot1/skid/link/robot2/scan_resp_to_robot1')
        # ideal: in the relay's place, on the other robot's side
        self.assertEqual(agent.keyframe_topic('robot2', 'robot1', 'ideal'), '/robot2/skid/out/keyframe')
        self.assertEqual(agent.scan_request_topic('robot2', 'robot1', 'ideal'), '/robot2/skid/link/robot1/scan_req_to_robot2')
        self.assertEqual(agent.scan_response_topic('robot2', 'robot1', 'ideal'), '/robot2/skid/out/scan_resp_to_robot1')
        with open(os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', '..', '..', '..', 'ros1', 'src',
                               'skidMergeNode.cpp')) as f:
            source = f.read()
        for text in ('"/skid/out/scan_req_to_', '"scan_req_to_" + robot_', '"scan_resp_to_" + ', '"keyframe"'):
            self.assertIn(text, source)

    def test_robot_launch_chooses_muitare_only_when_asked(self):
        import xml.etree.ElementTree as ET
        import launch_eval
        robot = os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', '..', '..', 'ros1', 'skid_exploration',
                             'launch', 'include', 'robot.launch')

        def chosen(env, planner='tare', baseline=True):
            got = []
            for i in ET.parse(robot).getroot().iter('include'):
                f = i.get('file', '')
                if not any(k in f for k in ('skid_tare', 'skid_mtare', 'skid_muitare')):
                    continue
                e = launch_eval.Evaluator({}, env)
                e.args.update({'planner': planner, 'baseline_tare': baseline})
                if e.value(i.get('if')) in (True, 'true', 'True'):
                    got.append(f.split('/')[-1])
            return got
        self.assertEqual(chosen({'SKID_BASELINE_TEAM': 'muitare'}), ['muitare.launch'])
        self.assertEqual(chosen({'SKID_BASELINE_TEAM': 'muitare'}, baseline=False), [])
        self.assertEqual(chosen({'SKID_BASELINE_TEAM': 'muitare'}, planner='gbplanner'), [])
        self.assertEqual(chosen({}), [])
        self.assertEqual(chosen({'SKID_BASELINE_TEAM': 'mtare'}), ['mtare.launch'])


if __name__ == '__main__':
    unittest.main()
