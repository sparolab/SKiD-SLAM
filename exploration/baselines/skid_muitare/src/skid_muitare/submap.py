"""The server's picture of one sub-map (robots whose frames are tied by a merge), without ROS.

MUI-TARE (re-implemented), the planner after the merge: RA-L Sec. IV-C, Alg. 2, Eq. 4. The paper's server holds a
"sub-map subspace manager" and a "sub-map keypose graph"; how two robots' TARE grids and roadmaps become one is not
described there. What is done here is this stack's decision and is named as such in the README:

- Every robot keeps its own TARE (its own grid, frame and roadmap). Nothing is re-anchored at a merge.
- The sub-map's subspaces are a lattice in the sub-map's frame (the frame of its first member) that coincides with
  that member's TARE cells. A cell of another member belongs to the subspace that holds its centre.
- A subspace is explored if any member reports a cell COVERED there, else exploring if any member reports one
  EXPLORING there.
- An exploring subspace that lies around a member and has viewpoints of that member's TARE (reported LOCAL) is no
  target of a route, for any robot: the robot that stands there covers it with its local path, as TARE's own tour
  leaves such cells out. It becomes a target when that robot has left it exploring behind, or when it has no
  viewpoint left (upstream tours such a cell from the second visit on; here it is a target at once).
- A cell around a member in which its local planner selects no viewpoint ("almost covered" in TARE, set covered
  when the robot leaves) is reported as covered from then on; a viewpoint selected in it later takes that back.
- The sub-map's roadmap is the union of the members' roadmaps plus "join edges" between nodes of different members
  that lie within JOIN_XY_M in the plane and JOIN_Z_M in height. The server cannot check such an edge against
  obstacles, hence the short distance (TARE's own node spacing).
- D' (Alg. 2 line 2): shortest path lengths on that roadmap between the members' positions and the exploring
  subspaces. A subspace no member can reach is left out and named.
- Not in the paper, which names no feedback from a robot's navigation: a member may report subspaces as blocked for
  itself (its navigation gave up on the way there). Such a subspace is never on that member's route; another member
  that reaches it may get it; blocked for every member that reaches it, it is left out like one without a way.
"""
import heapq
import math

try:                                    # the same lengths as shortest() below, in C: a roadmap has thousands of nodes
    import numpy
    from scipy.sparse import csr_matrix
    from scipy.sparse.csgraph import dijkstra
except ImportError:                     # pragma: no cover
    dijkstra = None

EXPLORING, COVERED, LOCAL = 1, 2, 3     # LOCAL: exploring, and the reporting robot's local planner has it
JOIN_XY_M = 1.0      # TARE's keypose_graph/kAddNodeMinDist
JOIN_Z_M = 1.0       # TARE's keypose_graph/kAddEdgeVerticalThreshold


def transform(T, p):
    """p (x, y, z) through the 4x4 row-major matrix T (nested lists or tuples)."""
    return tuple(T[i][0] * p[0] + T[i][1] * p[1] + T[i][2] * p[2] + T[i][3] for i in range(3))


def inverse(T):
    """Inverse of a rigid 4x4 transform."""
    R = [[T[j][i] for j in range(3)] for i in range(3)]
    t = [-sum(R[i][j] * T[j][3] for j in range(3)) for i in range(3)]
    return [R[0] + [t[0]], R[1] + [t[1]], R[2] + [t[2]], [0.0, 0.0, 0.0, 1.0]]


def compose(A, B):
    """A after B: p -> A (B p)."""
    return [[sum(A[i][k] * B[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


def planar(x, y, yaw, z=0.0):
    """The 4x4 transform of a frame at (x, y, z) turned by yaw."""
    c, s = math.cos(yaw), math.sin(yaw)
    return [[c, -s, 0.0, x], [s, c, 0.0, y], [0.0, 0.0, 1.0, z], [0.0, 0.0, 0.0, 1.0]]


class Member:
    """What one robot's helper last sent, in the robot's own frame, and that frame's place in the sub-map.

    cells: {own cell index: (centre, connection point or None, EXPLORING | COVERED)}
    nodes: [(x, y, z)], edges: [(i, j)] of its roadmap. to_submap: 4x4, own frame -> sub-map frame.
    """

    def __init__(self, name, to_submap, position, cells, nodes, edges, heard=True, blocked=()):
        """heard False: the server has not heard this robot for a while. What it last told stays in the sub-map, but
        no route starts at it and it is told nothing.
        blocked: [(x, y, z) own frame], centres of subspaces this robot's own navigation gave up on while a route led
        there (not in the paper; see Submap.problem)."""
        self.name, self.to_submap, self.position, self.heard = name, to_submap, tuple(position), heard
        self.blocked = [tuple(b) for b in blocked]
        self.cells, self.nodes, self.edges = dict(cells), [tuple(n) for n in nodes], [tuple(e) for e in edges]


class Subspace:
    def __init__(self, key):
        self.key = key
        self.reports = {}          # member name -> (own index, centre in the sub-map frame, connection point there, status)

    @property
    def status(self):
        states = [r[3] for r in self.reports.values()]
        return COVERED if COVERED in states else EXPLORING

    @property
    def local(self):
        """The members whose local planner has this subspace."""
        return sorted(name for name, r in self.reports.items() if r[3] == LOCAL)

    def target(self):
        """Where a robot goes for this subspace: the roadmap connection point of a member that holds it as exploring
        (the one nearest its own cell's centre when several do), and that member's name. None when no such member
        has a connection point for it: as in TARE itself, a cell without a way onto the roadmap is not toured.
        Asked only for subspaces that are not local."""
        best = None
        for name, (_, centre, connection, status) in sorted(self.reports.items()):
            if status != EXPLORING or connection is None:
                continue
            d = math.dist(connection, centre)
            if best is None or d < best[0]:
                best = (d, connection, name)
        return None if best is None else (best[1], best[2])


class Submap:
    def __init__(self, members, cell_size, cell_height, anchor=None):
        """members: [Member], the first one is the reference. anchor: a cell centre of the reference member in the
        sub-map frame (the lattice's phase); None: the reference member's first cell, or the origin if it has none."""
        self.members = list(members)
        self.size = (cell_size, cell_size, cell_height)
        if anchor is None:
            ref = self.members[0]
            anchor = transform(ref.to_submap, ref.cells[min(ref.cells)][0]) if ref.cells else (0.0, 0.0, 0.0)
        self.anchor = tuple(anchor)
        self.subspaces = {}
        for m in self.members:
            for index, (centre, connection, status) in m.cells.items():
                c = transform(m.to_submap, centre)
                s = self.subspaces.setdefault(self.key(c), Subspace(self.key(c)))
                s.reports[m.name] = (index, c, None if connection is None else transform(m.to_submap, connection), status)
        # member -> the subspaces it has reported as blocked for itself
        self.blocked = {m.name: {self.key(transform(m.to_submap, b)) for b in m.blocked} for m in self.members}
        self._roadmap()

    def key(self, p):
        return tuple(int(math.floor((p[i] - self.anchor[i]) / self.size[i] + 0.5)) for i in range(3))

    def centre(self, key):
        """The centre of a subspace in the sub-map frame."""
        return tuple(self.anchor[i] + key[i] * self.size[i] for i in range(3))

    def exploring(self):
        return [s for _, s in sorted(self.subspaces.items()) if s.status == EXPLORING]

    # --- the joined roadmap -------------------------------------------------------------------------------------
    def _roadmap(self):
        self.node_xyz, self.node_member, self.offset = [], [], {}
        self.adjacent = []
        for m in self.members:
            self.offset[m.name] = len(self.node_xyz)
            for n in m.nodes:
                self.node_xyz.append(transform(m.to_submap, n)); self.node_member.append(m.name); self.adjacent.append([])
            for i, j in m.edges:
                self._edge(self.offset[m.name] + i, self.offset[m.name] + j)
        self.join_edges = []
        buckets = {}
        for i, p in enumerate(self.node_xyz):
            buckets.setdefault((int(math.floor(p[0] / JOIN_XY_M)), int(math.floor(p[1] / JOIN_XY_M))), []).append(i)
        for (bx, by), inside in sorted(buckets.items()):
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    for j in buckets.get((bx + dx, by + dy), ()):
                        for i in inside:
                            if i < j and self.node_member[i] != self.node_member[j]:
                                a, b = self.node_xyz[i], self.node_xyz[j]
                                if math.hypot(a[0] - b[0], a[1] - b[1]) <= JOIN_XY_M and abs(a[2] - b[2]) <= JOIN_Z_M:
                                    self._edge(i, j); self.join_edges.append((i, j))

    def _edge(self, i, j):
        d = math.dist(self.node_xyz[i], self.node_xyz[j])
        self.adjacent[i].append((j, d)); self.adjacent[j].append((i, d))

    def nearest_node(self, point, member):
        """The node of that member's roadmap nearest the point (sub-map frame), and the distance to it; (None, inf)
        if the member has no roadmap."""
        best, at = math.inf, None
        start = self.offset[member]
        for i in range(start, len(self.node_xyz)):
            if self.node_member[i] != member:
                break
            d = math.dist(point, self.node_xyz[i])
            if d < best:
                best, at = d, i
        return at, best

    def shortest(self, source):
        """Dijkstra from a node: (length to every node, predecessor of every node)."""
        length = [math.inf] * len(self.node_xyz); before = [-1] * len(self.node_xyz)
        length[source] = 0.0
        heap = [(0.0, source)]
        while heap:
            d, i = heapq.heappop(heap)
            if d > length[i]:
                continue
            for j, w in self.adjacent[i]:
                if d + w < length[j]:
                    length[j] = d + w; before[j] = i
                    heapq.heappush(heap, (d + w, j))
        return length, before

    def shortest_many(self, sources, fast=True):
        """shortest() from each of the nodes."""
        if not sources or dijkstra is None or not fast:
            return [self.shortest(i) for i in sources]
        rows, cols, data = [], [], []
        for i, links in enumerate(self.adjacent):
            for j, w in links:
                rows.append(i); cols.append(j); data.append(max(w, 1e-9))     # an explicit zero would be "no edge"
        n = len(self.node_xyz)
        length, before = dijkstra(csr_matrix((data, (rows, cols)), shape=(n, n)), directed=True, indices=sources,
                                  return_predecessors=True)
        return [([float(v) for v in length[k]], [int(b) if b >= 0 else -1 for b in before[k]]) for k in range(len(sources))]

    # --- D' and the routes' geometry ----------------------------------------------------------------------------
    def problem(self):
        """The routing problem of this sub-map: members with a roadmap as starts, exploring subspaces as targets.

        Returns a dict: starts [member name], targets [Subspace], unreachable [Subspace] (no start reaches them),
        matrix [[m]] over starts then targets (math.inf where there is no way), and what paths() needs.

        Not in the paper: a subspace a member has reported as blocked for itself is no target of that member. forbidden
        [(start number, terminal number)] names those pairs: the matrix has no way from that start to it, and a solver
        must not put it on that start's route through another target either. A subspace that every start that has a
        way to it has blocked is unreachable (blocked_out counts those)."""
        starts = [m for m in self.members if m.nodes and m.heard]
        terminals = []                                   # (node, stub length, point)
        for m in starts:
            p = transform(m.to_submap, m.position)
            node, stub = self.nearest_node(p, m.name)
            terminals.append((node, stub, p))
        candidates = []
        for s in self.exploring():
            if s.local:
                continue
            point, holder = s.target() or (None, None)
            node, stub = self.nearest_node(point, holder) if holder is not None else (None, math.inf)
            candidates.append((s, node, stub, point))
        trees = self.shortest_many([t[0] for t in terminals])
        targets, unreachable, forbidden, blocked_out = [], [], [], 0
        for s, node, stub, point in candidates:
            ways = [k for k, tree in enumerate(trees) if node is not None and tree[0][node] < math.inf]
            closed = [k for k, m in enumerate(starts) if s.key in self.blocked[m.name]]
            if any(k not in closed for k in ways):
                forbidden += [(k, len(terminals)) for k in closed]
                targets.append(s); terminals.append((node, stub, point))
            else:
                unreachable.append(s)
                blocked_out += bool(ways)
        trees += self.shortest_many([t[0] for t in terminals[len(starts):]])
        n = len(terminals)
        matrix = [[0.0 if a == b else terminals[a][1] + trees[a][0][terminals[b][0]] + terminals[b][1] for b in range(n)] for a in range(n)]
        for k, t in forbidden:
            matrix[k][t] = math.inf
        return {'starts': [m.name for m in starts], 'targets': targets, 'unreachable': unreachable, 'matrix': matrix,
                'terminals': terminals, 'trees': trees, 'forbidden': forbidden, 'blocked_out': blocked_out}

    def path(self, problem, a, b):
        """The way from terminal a to terminal b on the joined roadmap: ([points in the sub-map frame, without a's own
        point, ending at b's point], number of join edges used, [their middle points])."""
        _, before = problem['trees'][a]
        chain, i = [], problem['terminals'][b][0]
        while i != -1:
            chain.append(i); i = before[i]
        chain.reverse()
        joins = [(i, j) for i, j in zip(chain, chain[1:]) if self.node_member[i] != self.node_member[j]]
        middles = [tuple((self.node_xyz[i][k] + self.node_xyz[j][k]) / 2 for k in range(3)) for i, j in joins]
        return [self.node_xyz[i] for i in chain] + [problem['terminals'][b][2]], len(joins), middles
