"""Geometry of ActiveMerge (RA-L Sec. IV-B): the way back along the agent's own trajectory, and the
greedy visit of the other agent's frame viewpoints (its key poses)."""
import heapq
import math

import numpy as np


def transform_points(T, points):
    """Apply a 4x4 homogeneous transform to (N, 3) points."""
    points = np.asarray(points, dtype=float).reshape(-1, 3)
    T = np.asarray(T, dtype=float)
    return points @ T[:3, :3].T + T[:3, 3]


def invert(T):
    T = np.asarray(T, dtype=float)
    out = np.eye(4)
    out[:3, :3] = T[:3, :3].T
    out[:3, 3] = -T[:3, :3].T @ T[:3, 3]
    return out


def polyline_length(points):
    points = np.asarray(points, dtype=float).reshape(-1, 3)
    return float(np.linalg.norm(np.diff(points, axis=0), axis=1).sum()) if len(points) > 1 else 0.0


def trajectory_graph(points, link_radius):
    """Adjacency lists of the past-trajectory graph: consecutive key poses are connected (the agent
    drove between them), and so are key poses closer than ``link_radius`` (where the trajectory
    passes the same place again, the way back can take the shortcut)."""
    points = np.asarray(points, dtype=float).reshape(-1, 3)
    n = len(points)
    neighbours = [[] for _ in range(n)]
    if n == 0:
        return neighbours
    d = np.linalg.norm(points[:, None, :] - points[None, :, :], axis=2)
    for i in range(n - 1):
        neighbours[i].append((i + 1, float(d[i, i + 1])))
        neighbours[i + 1].append((i, float(d[i, i + 1])))
    if link_radius > 0:
        ii, jj = np.nonzero(np.triu(d <= link_radius, 2))
        for i, j in zip(ii.tolist(), jj.tolist()):
            neighbours[i].append((j, float(d[i, j])))
            neighbours[j].append((i, float(d[i, j])))
    return neighbours


def astar(points, start, goals, link_radius):
    """A* on the trajectory graph from key pose ``start`` to the cheapest of ``goals``.

    Returns (indices from start to the goal, path length); ([], inf) without a route.
    The heuristic is the straight-line distance to the nearest goal (admissible).
    """
    points = np.asarray(points, dtype=float).reshape(-1, 3)
    goals = sorted(set(int(g) for g in goals))
    if not goals or not 0 <= start < len(points):
        return [], math.inf
    goal_set = set(goals)
    goal_points = points[goals]
    heuristic = np.linalg.norm(points[:, None, :] - goal_points[None, :, :], axis=2).min(axis=1)
    neighbours = trajectory_graph(points, link_radius)
    cost = {start: 0.0}
    parent = {}
    queue = [(float(heuristic[start]), start)]
    closed = set()
    while queue:
        _, node = heapq.heappop(queue)
        if node in closed:
            continue
        if node in goal_set:
            path = [node]
            while path[-1] in parent:
                path.append(parent[path[-1]])
            return path[::-1], cost[node]
        closed.add(node)
        for other, length in neighbours[node]:
            candidate = cost[node] + length
            if candidate < cost.get(other, math.inf):
                cost[other] = candidate
                parent[other] = node
                heapq.heappush(queue, (candidate + float(heuristic[other]), other))
    return [], math.inf


def nearest_index(points, position):
    points = np.asarray(points, dtype=float).reshape(-1, 3)
    if len(points) == 0:
        return -1
    return int(np.argmin(np.linalg.norm(points - np.asarray(position, dtype=float), axis=1)))


def path_to_overlap(points, position, overlap, link_radius):
    """GetClosestPathToOverlap: from the key pose nearest to ``position`` along the agent's own
    trajectory to the nearest key pose of the overlap. Returns (indices, length incl. the first hop)."""
    points = np.asarray(points, dtype=float).reshape(-1, 3)
    start = nearest_index(points, position)
    if start < 0:
        return [], math.inf
    path, length = astar(points, start, overlap, link_radius)
    if not path:
        return [], math.inf
    return path, length + float(np.linalg.norm(points[start] - np.asarray(position, dtype=float)))


def greedy_closest(position, targets, count):
    """The first ``count`` frame viewpoints of a greedy visit: the closest remaining one first, from
    ``position`` and then from each one visited. Returns the indices into ``targets`` in visiting order."""
    targets = np.asarray(targets, dtype=float).reshape(-1, 3)
    remaining = list(range(len(targets)))
    here = np.asarray(position, dtype=float)
    order = []
    while remaining and len(order) < count:
        d = np.linalg.norm(targets[remaining] - here, axis=1)
        k = int(np.argmin(d))
        here = targets[remaining[k]]
        order.append(remaining.pop(k))
    return order


class PathFollower:
    """Hands out waypoints along a list of points. The waypoint is the farthest point within
    ``lookahead`` of the robot along the path (at least the next point); the path advances once
    the robot is within ``reach_radius`` of the waypoint or of a point before it."""

    def __init__(self, points, reach_radius, lookahead):
        self.points = np.asarray(points, dtype=float).reshape(-1, 3)
        self.reach_radius = float(reach_radius)
        self.lookahead = float(lookahead)
        self.next = 0
        self.target = 0

    @property
    def done(self):
        return self.next >= len(self.points)

    def waypoint(self, position):
        position = np.asarray(position, dtype=float)
        if not self.done:
            window = self.points[self.next:self.target + 1, :2]
            reached = np.nonzero(np.linalg.norm(window - position[:2], axis=1) <= self.reach_radius)[0]
            if len(reached):
                self.next += int(reached[-1]) + 1
        if self.done:
            return None
        k = self.next
        travelled = float(np.linalg.norm(self.points[k] - position))
        while k + 1 < len(self.points):
            step = float(np.linalg.norm(self.points[k + 1] - self.points[k]))
            if travelled + step > self.lookahead:
                break
            travelled += step
            k += 1
        self.target = k
        return self.points[k].copy()
