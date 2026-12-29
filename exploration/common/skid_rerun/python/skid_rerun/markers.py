"""visualization_msgs/MarkerArray -> plain arrays for Rerun (no ROS, no Rerun: duck-typed messages).

GBPlanner 3's graphs in a robot map (viewer/rerun/marker_rerun.py, the replay viewer's converter, made
Rerun-free). convert(markers) -> {namespace: Layer}, all markers of a namespace merged, or CLEARED when the array
is a DELETEALL with nothing after it:
  LINE_LIST           -> strips (one per point pair), decimated evenly to at most `max_segments`
  LINE_STRIP          -> one strip
  SPHERE / CUBE / CYLINDER / ARROW / TEXT_VIEW_FACING (single) -> a point at the marker pose
  POINTS / SPHERE_LIST / CUBE_LIST -> points
Colours: the per-point colours when given, else the marker colour (RGBA 0-1 -> 0-255). Points are transformed by
the marker pose; the frame stays the marker header's (the caller places the layer in that frame).

PLANNER_TOPICS maps a GBPlanner visualization topic (relative to the robot's namespace) to the layer of the robot
map it goes to, and route() splits the global graph's frontier vertices off into the frontier layer. Text markers
(the frontier gains, vertex ids) are not drawn: frontiers without text.
"""
import math

import numpy as np

ARROW, CUBE, SPHERE, CYLINDER, LINE_STRIP, LINE_LIST, CUBE_LIST, SPHERE_LIST, POINTS, TEXT_VIEW_FACING = range(10)
ADD, MODIFY, DELETE, DELETEALL = 0, 1, 2, 3
POINT_TYPES = (POINTS, SPHERE_LIST, CUBE_LIST)
SINGLE_TYPES = (ARROW, CUBE, SPHERE, CYLINDER)
CLEARED = 'cleared'

# GBPlanner 3 MarkerArray topics (gbplanner_rviz.cpp, node handle in /<robot>) -> layer under /<robot>_map/planner
PLANNER_TOPICS = {
    'vis/planning_graph': 'local_graph',
    'vis/planning_global_graph': 'global_graph',
    'vis/best_planning_paths': 'paths/local',
    'vis/planning_global_path': 'paths/global',
    'vis/graph_vertices': 'vertices',
    'vis/volumetric_gains': 'volumetric_gains',
    'vis/no_gain_zone': 'no_gain_zone',
    'vis/planning_failed': 'planning_failed',
    'vis/shortest_paths': 'shortest_paths',
    'vis/planning_projected_graph': 'projected_graph',
}
# shown by default (with the frontiers, the planned path and the goal); the others are analysis layers
PLANNER_ON = ('local_graph', 'global_graph', 'paths')
FRONTIER_LAYER = 'frontiers'
# namespaces of the global graph that are its frontier vertices (gbplanner_rviz.cpp visualizeGlobalGraph)
FRONTIER_NS = {'global_graph': ('frontier',)}


class Layer:
    """One namespace: line strips (list of (n, 3) arrays) and points ((n, 3)), each with colours and radii."""

    def __init__(self):
        self.strips, self.strip_colors, self.strip_radii = [], [], []
        self.points, self.point_colors, self.point_radii = [], [], []

    def __bool__(self):
        return bool(self.strips or self.points)


def rgba(c):
    return [int(round(255 * max(0.0, min(1.0, float(v))))) for v in (c.r, c.g, c.b, c.a)]


def pose_matrix(marker):
    """(R 3x3, t 3) of the marker pose; the identity for a missing or zero quaternion."""
    p = getattr(marker, 'pose', None)
    if p is None:
        return np.eye(3), np.zeros(3)
    q = p.orientation
    x, y, z, w = q.x, q.y, q.z, q.w
    n = math.sqrt(x * x + y * y + z * z + w * w)
    if n < 1e-12:
        x, y, z, w = 0.0, 0.0, 0.0, 1.0
    else:
        x, y, z, w = x / n, y / n, z / n, w / n
    R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                  [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                  [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
    return R, np.array([p.position.x, p.position.y, p.position.z], dtype=float)


def marker_points(marker):
    R, t = pose_matrix(marker)
    pts = np.array([[p.x, p.y, p.z] for p in marker.points], dtype=float).reshape(-1, 3)
    return pts @ R.T + t


def marker_colors(marker, n):
    cs = list(getattr(marker, 'colors', []) or [])
    if len(cs) == n and n:
        return np.array([rgba(c) for c in cs], dtype=np.uint8)
    return np.tile(np.array(rgba(marker.color), dtype=np.uint8), (n, 1))


def namespace(marker):
    return (getattr(marker, 'ns', '') or 'default').strip('/').replace('/', '_') or 'default'


def convert(markers, max_segments=4000, point_radius=None, line_radius=None):
    """MarkerArray.markers -> {namespace: Layer}, or CLEARED (see the module doc)."""
    groups = {}
    cleared = False
    for m in markers:
        action = getattr(m, 'action', ADD)
        if action == DELETEALL:
            cleared = True
            groups.clear()
            continue
        if action == DELETE or m.type == TEXT_VIEW_FACING:
            continue
        g = groups.setdefault(namespace(m), Layer())
        if m.type == LINE_LIST:
            pts = marker_points(m)
            k = len(pts) // 2
            if k == 0:
                continue
            g.strips.extend(pts[:2 * k].reshape(k, 2, 3))
            g.strip_colors.extend(marker_colors(m, len(pts))[:2 * k:2])
            g.strip_radii.extend([line_radius or max(0.01, 0.5 * m.scale.x)] * k)
        elif m.type == LINE_STRIP:
            pts = marker_points(m)
            if len(pts) < 2:
                continue
            g.strips.append(pts)
            g.strip_colors.append(marker_colors(m, len(pts))[0])
            g.strip_radii.append(line_radius or max(0.01, 0.5 * m.scale.x))
        elif m.type in POINT_TYPES:
            pts = marker_points(m)
            g.points.extend(pts)
            g.point_colors.extend(marker_colors(m, len(pts)))
            g.point_radii.extend([point_radius or max(0.02, 0.5 * m.scale.x)] * len(pts))
        elif m.type in SINGLE_TYPES:
            _, t = pose_matrix(m)
            g.points.append(t)
            g.point_colors.append(marker_colors(m, 1)[0])
            g.point_radii.append(point_radius or max(0.02, 0.5 * max(m.scale.x, m.scale.y, m.scale.z)))
    if cleared and not groups:
        return CLEARED
    for g in groups.values():
        if len(g.strips) > max_segments > 0:
            keep = np.linspace(0, len(g.strips) - 1, max_segments).astype(int)
            g.strips = [g.strips[i] for i in keep]
            g.strip_colors = [g.strip_colors[i] for i in keep]
            g.strip_radii = [g.strip_radii[i] for i in keep]
    return {ns: g for ns, g in groups.items() if g}


def route(layer, converted):
    """Entity paths (relative to the robot map) of one converted MarkerArray of `layer`:
    {relative path: Layer}, or CLEARED. The global graph's frontier vertices go to the frontier layer."""
    if converted is CLEARED:
        return CLEARED
    frontier_ns = FRONTIER_NS.get(layer, ())
    out = {}
    for ns, g in converted.items():
        if ns in frontier_ns:
            out['%s/%s' % (FRONTIER_LAYER, layer)] = g
        else:
            out['planner/%s/%s' % (layer, ns)] = g
    return out
