"""MUI-TARE's merge stage on the team's server, without ROS (RA-L Sec. IV-A/B, Alg. 1).

What the server has: every robot's keyframes as this environment's robots broadcast them (pose in the robot's own
map frame, place descriptor), the robots' positions, and two things it can ask for: a keyframe's scan from the robot
that made it, and the registration of two point clouds.

Every ``period_s``, for each pair of robots that are not in one sub-map yet:
    matched sequence   AutoMerge-style selection on the two descriptor histories (sequence.py)
    IsMatchValid, w    the coordinator (Alg. 1 lines 3-7, Eq. 1)
    T                  the scans of the sequence's region are asked for, joined per robot in the frame of the
                       sequence's last matched keyframe as this environment's own registration joins them, and
                       registered by this environment's program and checks. T = map of a <- map of b.
    w >= w_thresh      SubmapMerge: T is the merge's transform (given out once, not refined later)
    w <  w_thresh      ActiveMerge with T as the rough transform: the coordinator drives the nearer robot
One registration per pair at a time. A scan that does not come within ``scan_timeout_s`` (this environment's own
wait for a scan) counts as missing.
"""
import itertools
import time

import numpy as np

from .coordinator import Coordinator, Registration
from .sequence import KeyframeStore, OnlineParams, select_overlap
from .trajectory import invert

MIN_RANGE_M = 3.0      # this environment's two-way check uses the points at least this far from their sensor
MIN_POINTS = 200       # ... and needs this many per side


def voxel(points, size):
    """The first point of every cell, as this environment's link thins a scan."""
    points = np.asarray(points, dtype=float).reshape(-1, 3)
    if not len(points):
        return points
    _, first = np.unique(np.floor(points / size).astype(np.int64), axis=0, return_index=True)
    return points[np.sort(first)]


def joined(scans, poses, anchor):
    """The scans (sensor frame) of one robot in the frame of the keyframe ``anchor``: (points, number of far points);
    the points at least MIN_RANGE_M from their own sensor come first."""
    back = invert(poses[anchor])
    far, near = [], []
    for k, points in scans.items():
        if points is None or not len(points):
            continue
        T = back @ poses[k]
        moved = points @ T[:3, :3].T + T[:3, 3]
        keep = np.linalg.norm(points, axis=1) >= MIN_RANGE_M
        far.append(moved[keep]); near.append(moved[~keep])
    if not far:
        return np.zeros((0, 3)), 0
    far, near = np.vstack(far), np.vstack(near)
    return np.vstack([far, near]), len(far)


class Stage:
    def __init__(self, robots, select=select_overlap, selection=OnlineParams(), coordinator=None, period_s=5.0,
                 scan_timeout_s=15.0, scan_memory=200):
        self.robots = list(robots)
        self.select, self.selection = select, selection
        self.coordinator = coordinator or Coordinator(self.robots)
        self.period_s, self.scan_timeout_s, self.scan_memory = float(period_s), float(scan_timeout_s), int(scan_memory)
        self.stores = {r: KeyframeStore(selection) for r in self.robots}
        self.poses = {r: {} for r in self.robots}        # keyframe id -> 4 x 4 (robot's map <- sensor)
        self.scans = {}                                  # (robot, keyframe id) -> points or None (missing); newest last
        self.jobs = {}                                   # pair -> job
        self.last_key, self.last_selection = {}, None
        self.count = 0
        self.select_calls, self.select_s, self.select_max_s = 0, 0.0, 0.0      # the selection's cost on the server
        self.merges = {}                                 # pair -> 4 x 4 (map of a <- map of b)
        self.records = []

    # inputs
    def on_keyframe(self, robot, ident, T, descriptor):
        if robot not in self.stores or not len(descriptor):
            return False
        T = np.asarray(T, dtype=float).reshape(4, 4)
        self.poses[robot][int(ident)] = T
        kept = self.stores[robot].add(ident, T[:3, 3], descriptor)
        if kept:
            self.coordinator.on_keyframe(robot, int(ident), T[:3, 3])
        return kept

    def on_pose(self, robot, position):
        if robot in self.stores:
            self.coordinator.on_pose(robot, position)

    def on_scan(self, robot, ident, points):
        key = (robot, int(ident))
        self.scans.pop(key, None)
        self.scans[key] = None if points is None else np.asarray(points, dtype=float).reshape(-1, 3)
        while len(self.scans) > self.scan_memory:
            self.scans.pop(next(iter(self.scans)))

    # the cycle
    def step(self, now):
        """Returns (scans to ask for [(robot, keyframe id)], registrations to run [job]). A job is given back to
        on_registered() with the registration's answer."""
        ask, ready = [], []
        if self.last_selection is None or now - self.last_selection >= self.period_s:
            self.last_selection = now
            for a, b in itertools.combinations(self.robots, 2):
                ask += self._select(a, b, now)
        for pair, job in list(self.jobs.items()):
            if job['state'] != 'scans':
                continue
            missing = [k for k in job['want'] if k not in self.scans]
            if missing and now - job['asked'] < self.scan_timeout_s:
                continue
            job['state'], job['missing'] = 'registering', len(missing) + sum(self.scans.get(k) is None for k in job['want'] if k in self.scans)
            a, b = pair
            job['target'], job['target_far'] = joined({k: self.scans.get((a, k)) for k in job['region_a']}, self.poses[a], job['anchor'][0])
            job['source'], job['source_far'] = joined({k: self.scans.get((b, k)) for k in job['region_b']}, self.poses[b], job['anchor'][1])
            ready.append(job)
        return ask, ready

    def _select(self, a, b, now):
        pair = (a, b)
        if pair in self.jobs or self.coordinator._closed(pair):
            return []
        ids_a, _, desc_a = self.stores[a].arrays()
        ids_b, _, desc_b = self.stores[b].arrays()
        started = time.perf_counter()
        overlap = self.select(ids_a, desc_a, ids_b, desc_b, self.selection) if len(ids_a) and len(ids_b) else None
        self.select_calls += 1
        self.select_s += time.perf_counter() - started
        self.select_max_s = max(self.select_max_s, time.perf_counter() - started)
        if overlap is None:
            return []
        key = (tuple(overlap.pairs), tuple(overlap.region_a), tuple(overlap.region_b))
        if self.last_key.get(pair) == key:
            return []
        self.last_key[pair] = key
        self.count += 1
        sequence = overlap.sequence(a, b, now, self.count)
        valid, reason, w = self.coordinator.on_sequence(sequence, now)
        record = {'t': now, 'event': 'selection', 'pair': [a, b], 'selection_id': self.count, 'length': overlap.length,
                  'distance': overlap.distance, 'reverse': bool(overlap.reverse), 'score': overlap.score, 'w': w,
                  'valid': bool(valid), 'reason': reason, 'history': [len(ids_a), len(ids_b)],
                  'scans': [len(overlap.region_a), len(overlap.region_b)]}
        self.records.append(record)
        if not valid:
            return []
        anchor = sequence.representative
        want = [(a, k) for k in overlap.region_a] + [(b, k) for k in overlap.region_b]
        self.jobs[pair] = {'pair': pair, 'id': self.count, 'state': 'scans', 'asked': now, 'want': want, 'anchor': anchor,
                           'region_a': list(overlap.region_a), 'region_b': list(overlap.region_b)}
        return [k for k in want if self.scans.get(k) is None]

    def on_registered(self, job, accepted, T_anchor, now, info=None):
        """The registration's answer for a job: T_anchor = job's anchor keyframe of a <- anchor keyframe of b.
        Returns the merge (a, b, T map of a <- map of b) when this registration merges the two sub-maps, else None."""
        pair = job['pair']
        self.jobs.pop(pair, None)
        a, b = pair
        T = None
        if T_anchor is not None and np.all(np.isfinite(T_anchor)):
            T = self.poses[a][job['anchor'][0]] @ np.asarray(T_anchor, dtype=float).reshape(4, 4) @ invert(self.poses[b][job['anchor'][1]])
        action, reason = self.coordinator.on_registration(
            Registration(job['id'], a, b, job['anchor'][0], job['anchor'][1], bool(accepted), T), now)
        record = {'t': now, 'event': 'registration', 'pair': [a, b], 'selection_id': job['id'], 'accepted': bool(accepted),
                  'action': action, 'reason': reason, 'missing_scans': job.get('missing', 0),
                  'points': [int(len(job.get('target', ()))), int(len(job.get('source', ())))],
                  'far_points': [int(job.get('target_far', 0)), int(job.get('source_far', 0))]}
        record.update(info or {})
        self.records.append(record)
        if accepted and action == 'forward' and reason == 'inner_connection_reached':
            self.merges[pair] = T
            self.coordinator.on_pair_merged(a, b, now)
            self.records.append({'t': now, 'event': 'submap_merge', 'pair': [a, b], 'selection_id': job['id'],
                                 'T': [[round(float(v), 6) for v in row] for row in T]})
            return a, b, T
        return None

    def active(self, now):
        """{robot: waypoint (x, y, z) in its own map frame} for the robots ActiveMerge drives now."""
        waypoints = self.coordinator.tick(now)
        self.records += [dict(e) for e in self.coordinator.events]
        self.coordinator.events = []
        return {r: tuple(float(v) for v in w) for r, w in waypoints.items()}

    def drain(self):
        out, self.records = self.records, []
        return out
