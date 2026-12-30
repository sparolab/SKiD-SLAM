"""The team's server without ROS: which robots share a sub-map, and what each of them is told every cycle.

MUI-TARE (re-implemented). Before a merge every robot explores alone (TARE as upstream has it): the server tells it
nothing. A merge ties two robots' frames by a transform (the output of the merge stage, RA-L Alg. 1); robots tied to
each other, directly or through others, are one sub-map, whose frame is that of its first member in the team's order.
Per sub-map and cycle: the members' cells and roadmaps are joined (submap.py), the routing problem is solved by the
solver given (Eq. 4), and each member that is heard gets its route and the list of its cells that are a teammate's
(plan.py).
"""
import time

from . import plan
from . import submap as sm

IDENTITY = [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]]


class Team:
    def __init__(self, robots, solve, hold_s=10.0):
        """robots: the team in its order. solve(matrix, n_starts, forbidden) -> [[node]] per start, or None
        (forbidden: [(start, node)], a node that is on no route of that start).
        hold_s: a member not heard for longer is no start and is told nothing (the robots drop what the server told
        them after the same time)."""
        self.robots, self.solve, self.hold_s = list(robots), solve, float(hold_s)
        self.pairs = {}            # (a, b) -> T with p_a = T p_b
        self.states = {}           # robot -> {'t', 'position', 'cells', 'cell_size', 'cell_height', 'nodes', 'edges'}
        self.owner = {}            # (reference robot, subspace key) -> member: the last cycle's, to count changes

    def merge(self, a, b, T):
        """The merge stage found b's frame in a's: p_a = T p_b. A later transform for the same pair replaces it."""
        if a in self.robots and b in self.robots and a != b:
            self.pairs[(a, b)] = [list(row) for row in T]
            self.pairs[(b, a)] = sm.inverse(T)

    def state(self, robot, t, position, cells, cell_size, cell_height, roadmap=None, blocked=()):
        """What a robot's helper sent. roadmap: (nodes, edges) or None (this message has none: the last one stays).
        blocked: [(x, y, z) own frame], the subspace centres the robot's navigation gave up on (the helper keeps the
        list and sends all of it every time)."""
        if robot not in self.robots:
            return
        old = self.states.get(robot, {})
        nodes, edges = roadmap if roadmap is not None else (old.get('nodes', []), old.get('edges', []))
        self.states[robot] = {'t': t, 'position': tuple(position), 'cells': dict(cells), 'cell_size': cell_size,
                              'cell_height': cell_height, 'nodes': nodes, 'edges': edges,
                              'blocked': [tuple(b) for b in blocked]}

    def submaps(self):
        """[[robot]] with two members at least, each in the team's order, and {robot: 4x4 own frame -> sub-map frame}."""
        seen, out = set(), []
        for first in self.robots:
            if first in seen:
                continue
            frames, queue = {first: IDENTITY}, [first]
            while queue:
                a = queue.pop(0)
                for (x, b), T in sorted(self.pairs.items()):
                    if x == a and b not in frames:
                        frames[b] = sm.compose(frames[a], T)
                        queue.append(b)
            seen |= set(frames)
            if len(frames) > 1:
                out.append(([r for r in self.robots if r in frames], frames))
        return out

    def step(self, now):
        """One cycle. Returns ({robot: {'route', 'not_mine', 'hold', 'cells'}}, [one record per sub-map])."""
        told, records = {}, []
        for robots, frames in self.submaps():
            with_state = [r for r in robots if r in self.states]
            record = {'t': round(now, 3), 'members': robots, 'heard': [r for r in with_state if now - self.states[r]['t'] <= self.hold_s]}
            if not record['heard'] or with_state[0] != robots[0]:
                # nobody to tell, or the member whose cells are the sub-map's lattice has not been heard yet
                record['planned'] = False
                records.append(record)
                continue
            members = [sm.Member(r, frames[r], self.states[r]['position'], self.states[r]['cells'], self.states[r]['nodes'],
                                 self.states[r]['edges'], heard=r in record['heard'], blocked=self.states[r]['blocked'])
                       for r in with_state]
            reference = self.states[robots[0]]
            started = time.monotonic()
            submap = sm.Submap(members, reference['cell_size'], reference['cell_height'])
            problem = submap.problem()
            routes = self.solve(problem['matrix'], len(problem['starts']), problem['forbidden']) if problem['starts'] else []
            record['solve_ms'] = round((time.monotonic() - started) * 1000.0, 1)
            record['routes_found'] = routes is not None
            if routes is None:                       # no set of routes: every member is told what is covered, no more
                routes = [[] for _ in problem['starts']]
            said, stats = plan.tell(submap, problem, routes)
            changes = 0
            owner = {}
            for name, entry in said.items():
                for key in entry['cells']:
                    owner[(robots[0], key)] = name
                    changes += self.owner.get((robots[0], key), name) != name
            self.owner = {k: v for k, v in self.owner.items() if k[0] != robots[0]}
            self.owner.update(owner)
            record.update({'planned': True, 'starts': problem['starts'], 'exploring': len(submap.exploring()),
                           'targets': len(problem['targets']), 'unreachable': len(problem['unreachable']),
                           'longest_m': round(stats['longest_m'], 1), 'sum_m': round(stats['sum_m'], 1),
                           'join_edges': len(submap.join_edges), 'join_edges_used': stats['join_edges_used'],
                           'join_edge_positions': [[round(v, 1) for v in p] for p in stats['join_edge_positions']],
                           'cells': {name: len(entry['cells']) for name, entry in said.items()},
                           'not_mine': {name: len(entry['not_mine']) for name, entry in said.items()},
                           'owner_changes': changes,
                           # not in the paper: subspaces a member's navigation gave up on (centres, sub-map frame), and
                           # how many of the unreachable ones have a way but are blocked for all who have it
                           'blocked': {m.name: [[round(v, 1) for v in submap.centre(key)] for key in sorted(submap.blocked[m.name])]
                                       for m in members if submap.blocked[m.name]},
                           'blocked_out': problem['blocked_out']})
            told.update(said)
            records.append(record)
        return told, records
