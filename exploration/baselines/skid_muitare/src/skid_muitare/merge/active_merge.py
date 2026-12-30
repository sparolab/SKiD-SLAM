"""ActiveMerge of MUI-TARE (RA-L Sec. IV-B) for one agent, the Merge Agent, and one candidate overlap.

BACK_TO_OVERLAP  the agent returns to the overlap along its own past trajectory (A* on the
                 trajectory graph).
ACTIVE_MERGE     the other agent's frame viewpoints (its key poses), transformed into this agent's
                 frame with the rough transform T: the agent visits A_dist of them outside the
                 overlap (Eq. 2), the closest one not yet visited first. The verification gain
                 (Eq. 3) is evaluated on the way: below its threshold the overlap is invalid. The
                 agent goes on (A_dist again from the w it has then) until the inner connection
                 reaches its threshold and the sub-maps are merged.
MERGED, INVALID  final. The caller gives the robot back to its exploration planner.

The paper gives the two phases in its text; the state names are ours. Not in the paper, decided here: a time
limit for the way back (Eq. 3 starts when the agent starts to extend the overlap), and an agent that has no
frame viewpoint left to visit gives up after ``no_target_timeout_s``.
"""
from dataclasses import dataclass
import enum
import math

import numpy as np

from .inner_connection import ConnectionParams, estimate_dist, inner_connection, verification_gain
from .trajectory import PathFollower, greedy_closest, path_to_overlap, transform_points


class State(enum.Enum):
    BACK_TO_OVERLAP = 'BACK_TO_OVERLAP'
    ACTIVE_MERGE = 'ACTIVE_MERGE'
    MERGED = 'MERGED'
    INVALID = 'INVALID'


@dataclass(frozen=True)
class ActiveMergeParams:
    keyframe_spacing_m: float = 1.0     # one frame viewpoint of an overlap per this many metres of path
    link_radius_m: float = 2.0          # trajectory graph: key poses this close are connected
    overlap_radius_m: float = 3.0       # the agent is in the overlap within this distance of it
    reach_radius_m: float = 1.5         # a path point counts as reached
    visited_radius_m: float = 2.0       # a key pose of the other agent counts as visited
    waypoint_lookahead_m: float = 3.0   # waypoint handed to the local planner, along the path
    back_timeout_s: float = 180.0
    no_target_timeout_s: float = 30.0

    def __post_init__(self):
        if min(self.keyframe_spacing_m, self.overlap_radius_m, self.reach_radius_m, self.visited_radius_m,
               self.waypoint_lookahead_m, self.back_timeout_s, self.no_target_timeout_s) <= 0:
            raise ValueError('ActiveMerge distances and time limits must be positive')


class Track:
    """Key poses of one robot in its own map frame, addressed by keyframe id."""

    def __init__(self, ids=(), positions=()):
        self.ids = np.asarray(ids, dtype=np.int64).reshape(-1)
        self.positions = np.asarray(positions, dtype=float).reshape(-1, 3)
        if len(self.ids) != len(self.positions):
            raise ValueError('one position per keyframe id')

    def __len__(self):
        return len(self.ids)

    def indices(self, ids):
        """Indices of the given keyframe ids that are still in the track."""
        wanted = set(int(i) for i in ids)
        return [k for k, i in enumerate(self.ids.tolist()) if i in wanted]


def spaced_count(points, spacing):
    """Number of key poses left when every kept one is at least ``spacing`` (xy) from the kept ones
    before it: the length of an overlap in keyframes of that spacing."""
    kept, limit = [], spacing * (1.0 - 1e-6)
    for p in np.asarray(points, dtype=float).reshape(-1, 3):
        if all(np.hypot(p[0] - q[0], p[1] - q[1]) >= limit for q in kept):
            kept.append(p)
    return len(kept)


class ActiveMerge:
    def __init__(self, agent, other, T_agent_other, w, distance, length, own_overlap, other_overlap, now,
                 conn=ConnectionParams(), params=ActiveMergeParams()):
        self.agent, self.other = agent, other
        self.conn, self.params = conn, params
        self.T = np.asarray(T_agent_other, dtype=float).reshape(4, 4)
        self.w, self.distance, self.length = float(w), float(distance), float(length)
        self.own_overlap = set(int(i) for i in own_overlap)
        self.other_overlap = set(int(i) for i in other_overlap)
        self.state = State.BACK_TO_OVERLAP
        self.reason = ''
        self.created = float(now)
        self.t0 = None                 # start of ACTIVE_MERGE
        self.w0 = None                 # inner connection when active merging started
        self.travelled = 0.0           # metres driven since then (logged; Eq. 3 uses the time)
        self.gain = math.inf
        self.a_dist = 0.0              # Eq. 2: frame viewpoints still to visit
        self.planned = 0               # frame viewpoints of the path planned last
        self.merge_ready = self.w >= conn.w_thresh
        self._distance_sum, self._distance_n = float(distance), float(length)   # of every sequence so far
        self.visited = set()
        self.follower = None
        self.path = np.empty((0, 3))
        self._replan = True
        self._last_position = None
        self._no_target_since = None
        self.events = []

    # Inputs between steps.
    def update_connection(self, w, distance, length, own_overlap, other_overlap):
        """A new matched sequence of this overlap. The overlap grows by its keyframes. Its inner
        connection is the largest one any of its sequences has had: the online selection reports
        one sequence per period, and a later, shorter one of the same overlap does not undo what
        was matched before."""
        if float(w) > self.w:
            self.w, self.distance, self.length = float(w), float(distance), float(length)
        self.own_overlap |= set(int(i) for i in own_overlap)
        self.other_overlap |= set(int(i) for i in other_overlap)
        self.merge_ready = self.w >= self.conn.w_thresh
        self._replan = True

    def extend(self, distance, length, own_overlap, other_overlap, own, other):
        """A new matched sequence of this overlap, with the two tracks. The inner connection is
        that of the whole overlap verified so far: L is the number of matched key poses of all its
        sequences at the keyframe spacing (the smaller count of the two robots), the descriptor
        distance their mean per matched keyframe times that L (Eq. 1 sums over the overlap's frames). The
        selection reports one run per period; the run matched while the
        agent follows the other robot is a new run unless the agent drove the old overlap again."""
        self.own_overlap |= set(int(i) for i in own_overlap)
        self.other_overlap |= set(int(i) for i in other_overlap)
        self._distance_sum += float(distance)
        self._distance_n += float(length)
        spacing = self.params.keyframe_spacing_m
        whole = min(spaced_count(own.positions[own.indices(self.own_overlap)], spacing),
                    spaced_count(other.positions[other.indices(self.other_overlap)], spacing))
        total = max(float(length), float(whole))
        whole_distance = self._distance_sum / self._distance_n * total if self._distance_n > 0 else float(distance)
        w = inner_connection(whole_distance, total, self.conn)
        if w > self.w:
            self.w, self.distance, self.length = w, whole_distance, total
        self.merge_ready = self.w >= self.conn.w_thresh
        self._replan = True

    def update_transform(self, T_agent_other):
        self.T = np.asarray(T_agent_other, dtype=float).reshape(4, 4)
        self._replan = True

    def finish(self, merged, reason=''):
        if self.done:
            return
        self.state = State.MERGED if merged else State.INVALID
        self.reason = reason or ('merged' if merged else 'cancelled')
        self.follower = None
        self.events.append({'event': 'active_merge_finished', 'state': self.state.value, 'reason': self.reason})

    @property
    def done(self):
        return self.state in (State.MERGED, State.INVALID)

    @property
    def progress(self):
        return self.travelled

    def _overlap_points(self, own, other):
        own_points = own.positions[own.indices(self.own_overlap)]
        other_points = transform_points(self.T, other.positions[other.indices(self.other_overlap)])
        return own_points, other_points

    def _hold(self, position):
        return np.asarray(position, dtype=float).copy()

    def step(self, now, position, own, other):
        """Advance the state machine. Returns the waypoint in the agent's map frame (x, y, z), or
        None once the merge is over (MERGED or INVALID)."""
        if self.done:
            return None
        position = np.asarray(position, dtype=float).reshape(3)
        own_points, other_points = self._overlap_points(own, other)
        if len(own_points) == 0 and len(other_points) == 0:
            self.finish(False, 'overlap_no_longer_in_history')
            return None

        if self.state == State.BACK_TO_OVERLAP:
            every = np.vstack([own_points, other_points])
            if np.linalg.norm(every[:, :2] - position[:2], axis=1).min() <= self.params.overlap_radius_m:
                self.state = State.ACTIVE_MERGE
                self.t0, self.w0 = float(now), self.w
                self.travelled, self._last_position = 0.0, position.copy()
                self.follower, self._replan = None, True
                self.events.append({'event': 'active_merge_started', 'w_start': self.w0})
            elif now - self.created > self.params.back_timeout_s:
                self.finish(False, 'back_to_overlap_timeout')
                return None
            else:
                if self.follower is None or self.follower.done or self._replan:
                    self._plan_back(position, own, own_points, other_points)
                waypoint = self.follower.waypoint(position)
                return self._at_height(waypoint if waypoint is not None else position, position)

        # ACTIVE_MERGE
        self.travelled += float(np.linalg.norm(position[:2] - self._last_position[:2]))
        self._last_position = position.copy()
        self.gain = verification_gain(self.w, self.w0, max(float(now) - self.t0, 0.0), self.conn)
        if self.gain < self.conn.gain_thresh:
            # also with the inner connection at its threshold: the merge then waits for a registration
            # that passes, and the caller keeps the overlap as verified
            self.finish(False, 'verification_gain_below_threshold')
            return None

        outside = np.array([i for i in other.ids.tolist() if i not in self.other_overlap], dtype=np.int64)
        targets = transform_points(self.T, other.positions[other.indices(outside)]) if len(outside) else np.empty((0, 3))
        if len(outside):
            near = np.linalg.norm(targets[:, :2] - position[:2], axis=1) <= self.params.visited_radius_m
            self.visited |= set(outside[near].tolist())
        if self._replan or self.follower is None or self.follower.done:
            keep = np.array([i not in self.visited for i in outside.tolist()], dtype=bool)
            self._plan_visit(position, targets[keep] if len(outside) else targets)
        waypoint = self.follower.waypoint(position) if self.follower is not None else None
        if waypoint is None:
            if self._no_target_since is None:
                self._no_target_since = float(now)
            if not self.merge_ready and now - self._no_target_since > self.params.no_target_timeout_s:
                self.finish(False, 'no_key_pose_outside_overlap')
                return None
            return self._hold(position)
        self._no_target_since = None
        return self._at_height(waypoint, position)

    @staticmethod
    def _at_height(waypoint, position):
        """The other agent's key poses are at its sensor height: keep the agent's own height."""
        out = np.asarray(waypoint, dtype=float).copy()
        out[2] = position[2]
        return out

    def _plan_back(self, position, own, own_points, other_points):
        indices = own.indices(self.own_overlap)
        route, length = path_to_overlap(own.positions, position, indices, self.params.link_radius_m)
        if route:
            self.path = own.positions[route]
        else:
            # No own key pose of the overlap is left in the history: head for the overlap itself.
            every = np.vstack([own_points, other_points])
            k = int(np.argmin(np.linalg.norm(every[:, :2] - position[:2], axis=1)))
            self.path, length = every[k:k + 1], float(np.linalg.norm(every[k] - position))
        self.follower = PathFollower(self.path, self.params.reach_radius_m, self.params.waypoint_lookahead_m)
        self._replan = False
        self.events.append({'event': 'back_to_overlap', 'path_points': int(len(self.path)), 'path_length_m': length})

    def _plan_visit(self, position, targets):
        self._replan = False
        # Eq. 2 counts frame viewpoints; a part of one is a whole one to visit, and a connection already at its
        # threshold (the merge is on its way) still gets the next one
        self.a_dist = estimate_dist(self.w, self.conn) if self.w < self.conn.w_thresh else 0.0
        if len(targets) == 0:
            self.follower, self.path, self.planned = None, np.empty((0, 3)), 0
            return
        order = greedy_closest(position, targets, max(int(math.ceil(self.a_dist - 1e-9)), 1))
        self.path, self.planned = targets[order], len(order)
        self.follower = PathFollower(self.path, self.params.reach_radius_m, self.params.waypoint_lookahead_m)
        self.events.append({'event': 'frame_viewpoints_path', 'a_dist': self.a_dist, 'frame_viewpoints': self.planned,
                            'w': self.w})
