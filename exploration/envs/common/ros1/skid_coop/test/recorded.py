"""Readers for the recorded source-stack run (central relay) and the M2 replay (per-robot merges), and a stand-in for
the planner's side of the cooperative stage (gbplanner coop_team.h: Team::SetFrame / AddKnown / KnownCells), so
that a replay of CoopView can be compared with what the central relay gave the planners in that run.

  SKID_CENTRAL_COOP_RUN  the source stack's "ours" run with the central coop relay (GB_COOP=on, frames=merge), run
                dNyG2D: its coop_team.jsonl, coop_known_<robot>.bin, coop_status_<robot>.jsonl
                (default ~/research_ws/SKiD-SLAMpp/outputs/reference_central_coop_dNyG2D)
  SSPP_M2_RUN   the M2 replay of that run (per-robot merges; graph_<robot>.jsonl "frames" events)
                (default ~/research_ws/SKiD-SLAMpp/m2_results_20261217/m2_ideal_guided)
"""
import json
import math
import os
import struct

import numpy as np

CENTRAL_RUN = os.environ.get('SKID_CENTRAL_COOP_RUN',
                             os.path.expanduser('~/research_ws/SKiD-SLAMpp/outputs/reference_central_coop_dNyG2D'))
M2_RUN = os.environ.get('SSPP_M2_RUN',
                        os.path.expanduser('~/research_ws/SKiD-SLAMpp/m2_results_20261217/m2_ideal_guided'))
ROBOTS = ['robot1', 'robot2', 'robot3']


def available():
    need = [os.path.join(CENTRAL_RUN, 'coop_team.jsonl')]
    need += [os.path.join(CENTRAL_RUN, 'coop_known_%s.bin' % r) for r in ROBOTS]
    need += [os.path.join(CENTRAL_RUN, 'coop_status_%s.jsonl' % r) for r in ROBOTS]
    need += [os.path.join(M2_RUN, 'graph_%s.jsonl' % r) for r in ROBOTS]
    return all(os.path.exists(p) for p in need)


def pose6d(p):
    """4x4 of SKiD's Pose6D (x y z roll pitch yaw), as pcl::getTransformation: R = Rz(yaw) Ry(pitch) Rx(roll)."""
    x, y, z, roll, pitch, yaw = p
    cr, sr, cp, sp, cy, sy = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch), math.cos(yaw), math.sin(yaw)
    T = np.eye(4)
    T[:3, :3] = [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                 [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                 [-sp, cp * sr, cp * cr]]
    T[:3, 3] = [x, y, z]
    return T


def known_announcements(robot):
    """[(stamp, N x 4 float32)] of coop_known_<robot>.bin (float64 stamp, uint32 n, n x 4 float32)."""
    data = open(os.path.join(CENTRAL_RUN, 'coop_known_%s.bin' % robot), 'rb').read()
    out, i = [], 0
    while i < len(data):
        stamp, n = struct.unpack_from('<dI', data, i)
        i += 12
        out.append((stamp, np.frombuffer(data, '<f4', n * 4, i).reshape(n, 4)))
        i += 16 * n
    return out


def central_events():
    return [json.loads(line) for line in open(os.path.join(CENTRAL_RUN, 'coop_team.jsonl'))]


def central_status(robot):
    """[(stamp, joined, team_cells)] of the planner's counters in the central run."""
    rows = []
    for line in open(os.path.join(CENTRAL_RUN, 'coop_status_%s.jsonl' % robot)):
        v = json.loads(line)
        if v.get('event') == 'state':
            rows.append((v['stamp_s'], v['joined'], v['team_cells']))
    return rows


def merge_states(robot):
    """[(t, aligned_robots, 4x4 transforms)]: the robot's own merge as the M2 replay logged it (graph "frames":
    each robot's frame in this robot's frame, this robot at the identity), i.e. what skid_merge publishes as
    /<robot>/skid/map_merge/state (anchor = robot, T(robot/map <- mate/map))."""
    out = []
    for line in open(os.path.join(M2_RUN, 'graph_%s.jsonl' % robot)):
        v = json.loads(line)
        if v.get('type') != 'frames':
            continue
        names = sorted(v['frames'])
        out.append((v['replay_time'], names, [pose6d(v['frames'][r]) for r in names]))
    return out


class PlannerStandIn(object):
    """coop_team::Team of gbplanner (patch after_cute/gbplanner_ros.patch): known cells per teammate frame in its
    lattice, counted for the teammates whose frame has been set (KnownCells, the status' team_cells)."""

    def __init__(self, own_frame):
        self.own_frame = own_frame
        self.joined = set()
        self.cells = {}
        self.size = {}
        self.frames = {}
        self.poses = {}

    def mate_frame(self, frame, T):
        self.joined.add(frame)
        self.frames[frame] = T

    def team_known(self, frame, points):
        if not frame or frame == self.own_frame:
            return
        s = self.cells.setdefault(frame, set())
        for x, y, z, c in points:
            c = abs(float(c))
            if not c > 0:
                continue
            if frame in self.size and abs(self.size[frame] - c) > 1e-9:
                continue
            self.size[frame] = c
            s.add((math.floor(x / c), math.floor(y / c), math.floor(z / c)))

    def team_known_fast(self, frame, points):
        if not frame or frame == self.own_frame or not len(points):
            return
        c = abs(float(points[0, 3]))
        assert np.allclose(np.abs(points[:, 3]), c), 'one lattice per announcement expected'
        self.size.setdefault(frame, c)
        idx = np.floor(points[:, :3].astype(np.float64) / c).astype(np.int64)
        self.cells.setdefault(frame, set()).update(map(tuple, idx))

    def known_cells(self):
        return sum(len(self.cells.get(f, ())) for f in self.joined)
