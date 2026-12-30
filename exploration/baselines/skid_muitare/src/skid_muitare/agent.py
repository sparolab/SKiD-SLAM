"""A robot's side of the team without ROS: its own TARE's cells and roadmap as the server takes them."""
import math

EXPLORING, COVERED, LOCAL = 1, 2, 3


def roadmap(line_points):
    """The roadmap from the points of TARE's edge marker (a line list: two points per edge).
    Returns ([(x, y, z)], [(i, j)]); a node is a position to the millimetre."""
    index, nodes, edges = {}, [], set()
    ends = []
    for p in line_points:
        key = (round(p[0], 3), round(p[1], 3), round(p[2], 3))
        if key not in index:
            index[key] = len(nodes)
            nodes.append(key)
        ends.append(index[key])
    for a, b in zip(ends[0::2], ends[1::2]):
        if a != b:
            edges.add((min(a, b), max(a, b)))
    return nodes, sorted(edges)


def cells(exploring, covered, connection, local=()):
    """{cell index: (centre, connection point or None, status)} from the four clouds of the planner (lists of
    (x, y, z, intensity = cell index)). An exploring cell the planner leaves to its local planner is LOCAL. A cell
    in both lists is covered."""
    points = {int(round(p[3])): tuple(p[:3]) for p in connection}
    mine = set(int(round(p[3])) for p in local)
    out = {int(round(p[3])): (tuple(p[:3]), points.get(int(round(p[3]))), LOCAL if int(round(p[3])) in mine else EXPLORING)
           for p in exploring}
    out.update({int(round(p[3])): (tuple(p[:3]), None, COVERED) for p in covered})
    return out


def nan_point():
    return (math.nan, math.nan, math.nan)


# Not in the paper (safety fix of ours): the robot's own navigation gives up on a goal while a route of the
# server is in force. The verdict is the navigation's, in the environment's own two words: the state UNREACHABLE of
# its adapter, and the discs that adapter adds to the planner's no-go areas (SKID_ART_TARE_BLOCK). The helper takes
# (1) each new disc, and (2) the state UNREACHABLE with a goal inside a disc that is already there (the adapter adds
# no second disc for such a goal, so nothing else would tell), as "the cell this route leads to first cannot be reached
# by me", and tells the server, which keeps that cell off this robot's routes for the rest of the run.
def discs(points):
    """The discs of the navigation's no-go message, [(x, y, radius)] in the order of their numbers. points: [(x, y, z)]
    of the polygon, z = the number of the disc a corner belongs to (TARE's own way of telling polygons apart); a
    polygon circumscribes its disc."""
    corners = {}
    for x, y, z in points:
        corners.setdefault(int(round(z)), []).append((x, y))
    out = []
    for _, group in sorted(corners.items()):
        cx, cy = sum(c[0] for c in group) / len(group), sum(c[1] for c in group) / len(group)
        out.append((cx, cy, max(math.hypot(c[0] - cx, c[1] - cy) for c in group) * math.cos(math.pi / max(len(group), 3))))
    return out


def inside(point, found):
    """True when the point (x, y) lies in one of the discs [(x, y, radius)]."""
    return point is not None and any(math.hypot(point[0] - d[0], point[1] - d[1]) <= d[2] + 1e-6 for d in found)


def first_cell(route_is_cell, cell_centres):
    """The centre of the first cell of a route, or None (no cell on it, or the server gave no centres)."""
    return tuple(cell_centres[0]) if any(route_is_cell) and cell_centres else None


class Blocked:
    """The cells this robot's navigation gave up on while a route led to them: what the helper keeps, without ROS.

    cells: the centres of their subspaces (own frame), as the server named them with the route.
    A cell is blocked when the navigation's verdict falls while the server's route is what the planner follows: a
    plan heard within hold_s, a cell on its route, no ActiveMerge drive. For the second kind of verdict (UNREACHABLE,
    goal inside an old disc) also: the planner's own latest waypoint lies inside a disc, and the planner has given
    two waypoints at least since this cell became the route's first (the first one after a new route may still come
    from the route before it). on False: nothing is blocked, the verdicts are only told."""

    def __init__(self, cell_size, cell_height, hold_s, on=True):
        self.size, self.height, self.hold_s, self.on = float(cell_size), float(cell_height), float(hold_s), bool(on)
        self.cells, self.discs = [], []
        self.cell = self.plan_at = self.waypoint = self.state = self.goal = None
        self.waypoints = 0

    def same(self, a, b):
        return abs(a[0] - b[0]) < self.size / 2.0 and abs(a[1] - b[1]) < self.size / 2.0 and abs(a[2] - b[2]) < self.height / 2.0

    def held(self, cell):
        return any(self.same(cell, c) for c in self.cells)

    def plan(self, now, cell):
        """A plan of the server was passed on to the planner; cell: the centre of its route's first cell, or None."""
        if cell is None or self.cell is None or not self.same(cell, self.cell):
            self.waypoints = 0
        self.cell, self.plan_at = (None if cell is None else tuple(cell)), now

    def on_waypoint(self, point):
        """The planner gave a waypoint (x, y)."""
        self.waypoint = tuple(point[:2])
        self.waypoints += 1

    def why_not(self, now, driven):
        if driven:
            return 'ActiveMerge drives the robot'
        if self.plan_at is None or now - self.plan_at > self.hold_s:
            return 'no plan of the server in force'
        if self.cell is None:
            return 'the route has no cell'
        return '' if self.on else 'switched off'

    def _act(self, now, driven, kind, disc):
        why = self.why_not(now, driven)
        cell = None if why else self.cell
        new = cell is not None and not self.held(cell)
        if new:
            self.cells.append(cell)
        return {'event': kind, 'disc': [round(v, 2) for v in disc], 'cell_blocked': None if cell is None else [round(v, 2) for v in cell],
                'new': new, 'why_not': why}

    def nogo(self, now, points, driven=False):
        """The navigation's no-go message. Returns one record per disc that is new."""
        found = discs(points)
        fresh, self.discs = found[len(self.discs):], found
        return [self._act(now, driven, 'disc', d) for d in fresh]

    def status(self, now, state, goal, driven=False):
        """The navigation's state and goal (x, y) or None. Returns a record when a cell is blocked by it, else None."""
        self.state, self.goal = state, (None if goal is None else tuple(goal[:2]))
        if state != 'UNREACHABLE' or not inside(self.goal, self.discs) or not inside(self.waypoint, self.discs):
            return None
        if self.why_not(now, driven) or self.held(self.cell) or self.waypoints < 2:
            return None
        disc = min(self.discs, key=lambda d: math.hypot(self.goal[0] - d[0], self.goal[1] - d[1]))
        return self._act(now, driven, 'goal_in_disc', disc)


def state_topic(robot, server, link, at_server):
    """Where a robot's state is written (at_server False) and where the server reads it (True)."""
    if robot == server:
        return '/%s/muitare/state' % server
    if at_server and link == 'relay':
        return '/%s/skid/link/%s/muitare_state_to_%s' % (server, robot, server)
    return '/%s/skid/out/muitare_state_to_%s' % (robot, server)


def plan_topic(robot, server, link, at_server):
    """Where the server writes a robot's plan (at_server True) and where the robot reads it (False)."""
    if robot == server:
        return '/%s/muitare/plan' % server
    if not at_server and link == 'relay':
        return '/%s/skid/link/%s/muitare_plan_to_%s' % (robot, server, robot)
    return '/%s/skid/out/muitare_plan_to_%s' % (server, robot)


def active_topic(robot, server, link, at_server):
    """Where the server writes a robot's ActiveMerge word (at_server True) and where the robot reads it (False)."""
    if robot == server:
        return '/%s/muitare/active' % server
    if not at_server and link == 'relay':
        return '/%s/skid/link/%s/muitare_active_to_%s' % (robot, server, robot)
    return '/%s/skid/out/muitare_active_to_%s' % (server, robot)


# The environment's own records (every robot's merge node writes its keyframes and answers scan requests): where the
# server reads and writes them. With link 'ideal' the server reads a robot's side directly and writes its request
# where that robot's merge node listens, in the link relay's place.
def keyframe_topic(robot, server, link):
    if robot == server or link != 'relay':
        return '/%s/skid/out/keyframe' % robot
    return '/%s/skid/link/%s/keyframe' % (server, robot)


def scan_request_topic(robot, server, link):
    if link == 'relay':
        return '/%s/skid/out/scan_req_to_%s' % (server, robot)
    return '/%s/skid/link/%s/scan_req_to_%s' % (robot, server, robot)


def scan_response_topic(robot, server, link):
    if link == 'relay':
        return '/%s/skid/link/%s/scan_resp_to_%s' % (server, robot, server)
    return '/%s/skid/out/scan_resp_to_%s' % (robot, server)
