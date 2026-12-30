"""From a sub-map's routing problem to what each robot is told, without ROS.

Eq. 4 of the paper: routes through all exploring subspaces, one per member, such that the longest is as short as can
be (min-max multi-depot vehicle routing, open routes). The solver is given from outside (the or-tools program of this
package); exact() here is the reference for small cases and for the tests.
"""
import itertools
import math

from . import submap as sm


def route_length(matrix, start, order):
    total, at = 0.0, start
    for t in order:
        total += matrix[at][t]; at = t
    return total


def cost(matrix, routes):
    """(longest route, sum of the routes): compared in this order."""
    lengths = [route_length(matrix, k, r) for k, r in enumerate(routes)]
    return (max(lengths), sum(lengths)) if lengths else (0.0, 0.0)


def exact(matrix, n_starts, forbidden=()):
    """The best routes by subset dynamic programming; for at most about 10 targets. Returns [[target index]] per
    start (indices into the matrix), or None if some target cannot be reached by anyone.
    forbidden: [(start, target index)]: that target is on no route of that start."""
    forbidden = set(forbidden)
    n = len(matrix) - n_starts
    targets = list(range(n_starts, n_starts + n))
    best = []                                    # per start: {subset mask: (length, order)}
    for k in range(n_starts):
        table = {(1 << i, i): (matrix[k][targets[i]], (targets[i],)) for i in range(n)}
        for size in range(2, n + 1):
            for subset in itertools.combinations(range(n), size):
                mask = sum(1 << i for i in subset)
                for last in subset:
                    prev = mask ^ (1 << last)
                    cands = [(table[(prev, j)][0] + matrix[targets[j]][targets[last]], table[(prev, j)][1] + (targets[last],))
                             for j in subset if j != last and (prev, j) in table]
                    table[(mask, last)] = min(cands)
        per = {0: (0.0, ())}
        for (mask, _), value in table.items():
            if mask not in per or value < per[mask]:
                per[mask] = value
        best.append(per)
    full = (1 << n) - 1
    answer = None
    for owners in itertools.product(range(n_starts), repeat=n):
        masks = [sum(1 << i for i in range(n) if owners[i] == k) for k in range(n_starts)]
        if any((owners[i], targets[i]) in forbidden for i in range(n)):
            continue
        lengths = [best[k][masks[k]][0] for k in range(n_starts)]
        key = (max(lengths) if lengths else 0.0, sum(lengths))
        if answer is None or key < answer[0]:
            answer = (key, [list(best[k][masks[k]][1]) for k in range(n_starts)])
    assert sum(masks) == full or n == 0
    if answer is None or math.isinf(answer[0][0]):
        return None
    return answer[1]


def tell(submap, problem, routes):
    """What each member is told, from the routes over problem['matrix'] ([[terminal index]] per start).

    Returns ({member: {'route': [((x, y, z) own frame, is_cell)], 'not_mine': [(x, y, z) own frame], 'hold': bool,
    'cells': [subspace key], 'cell_centres': [(x, y, z) own frame, per cell of the route]}},
    {'join_edges_used': n, 'join_edge_positions': [...], 'longest_m': .., 'sum_m': ..}).
    Every member is told which of its own exploring cells are a teammate's: covered by one, on one's route, or
    around a teammate whose local planner has them. A cell the member itself has reported as blocked is in that list
    too (not in the paper): its own planner then leaves it out as well, and it does not keep the robot from ending. What is left to a member without a route (Eq. 4 may give a far
    robot nothing; a robot without a roadmap is no start) are the cells around itself and the cells no route reaches;
    with 'hold' it does not go home: a route has targets, or a teammate's local planner still has cells. A member
    the server does not hear is told nothing."""
    n_starts = len(problem['starts'])
    owner = {}                                       # subspace key -> member name
    told, joins, positions = {}, 0, []
    by_name = {m.name: m for m in submap.members}
    for k, name in enumerate(problem['starts']):
        back = sm.inverse(by_name[name].to_submap)
        route, at = [], k
        for t in routes[k]:
            points, used, middles = submap.path(problem, at, t)
            joins += used; positions += middles
            route += [(sm.transform(back, p), False) for p in points[:-1]] + [(sm.transform(back, points[-1]), True)]
            owner[problem['targets'][t - n_starts].key] = name
            at = t
        keys = [problem['targets'][t - n_starts].key for t in routes[k]]
        told[name] = {'route': route, 'cells': keys, 'cell_centres': [sm.transform(back, submap.centre(key)) for key in keys]}
    left = bool(problem['targets'])
    local = [s for s in submap.exploring() if s.local]
    for m in submap.members:
        if not m.heard:
            continue
        entry = told.setdefault(m.name, {'route': [], 'cells': [], 'cell_centres': []})
        not_mine = []
        for index, (centre, _, status) in sorted(m.cells.items()):
            if status == sm.COVERED:
                continue
            s = submap.subspaces[submap.key(sm.transform(m.to_submap, centre))]
            if s.status == sm.COVERED or owner.get(s.key, m.name) != m.name or (s.local and m.name not in s.local) or \
                    s.key in submap.blocked[m.name]:
                not_mine.append(tuple(centre))
        entry['not_mine'] = not_mine
        entry['hold'] = left or any(s.local != [m.name] for s in local)
    longest, total = cost(problem['matrix'], routes) if n_starts else (0.0, 0.0)
    return told, {'join_edges_used': joins, 'join_edge_positions': positions, 'longest_m': longest, 'sum_m': total}
