"""Adaptive overlap estimation of MUI-TARE (Alg. 1) for a team, without ROS.

For every matched sequence (from the AutoMerge-style selection):
    drop it if it is not valid (IsMatchValid: too short, or in an overlap removed before);
    w = inner connection (Eq. 1);
    T = rough transform (the registration of the sequence's region);
    w <  w_thresh: ActiveMerge(T, A_dist) with the agent closer to the overlap (Sec. IV-B, Eq. 2);
    w >= w_thresh: SubmapMerge(T): the registration is passed on to the map merger.

The server registers every candidate region. This class is the gate between a registration and the
merge of two sub-maps: an accepted registration merges ('forward') only when the inner connection of
its sequence has reached the threshold, otherwise it is kept as the rough transform of ActiveMerge
('demote').

Not in the paper, decided here: one ActiveMerge per robot at a time (a candidate whose two agents
are busy waits); robots already in one sub-map are not matched again; a removed overlap stays
removed for the keyframes it covered.
"""
from collections import OrderedDict
from dataclasses import dataclass, field
import math
from typing import List, Optional, Tuple

import numpy as np

from .active_merge import ActiveMerge, ActiveMergeParams, State, Track
from .inner_connection import ConnectionParams, inner_connection
from .trajectory import invert, path_to_overlap, transform_points


@dataclass
class MatchedSequence:
    """One matched sequence between two robots (target = first robot of the pair)."""
    target: str
    source: str
    pairs: List[Tuple[int, int]]            # matched keyframe ids (target, source), in sequence order
    length: int                             # L: number of consecutive matched keyframes
    distance: float                         # ||F_i - F_j||^2 of the matched keyframes
    region_a: List[int] = field(default_factory=list)   # keyframes exchanged for the registration
    region_b: List[int] = field(default_factory=list)
    stamp: float = 0.0
    selection_id: int = 0

    @property
    def representative(self):
        return tuple(self.pairs[-1])

    def to_dict(self):
        return {'target_robot_id': self.target, 'source_robot_id': self.source,
                'pairs': [[int(a), int(b)] for a, b in self.pairs], 'length': int(self.length),
                'distance': float(self.distance), 'keyframes_a': [int(i) for i in self.region_a],
                'keyframes_b': [int(i) for i in self.region_b], 'stamp': float(self.stamp),
                'selection_id': int(self.selection_id)}

    @classmethod
    def from_dict(cls, d):
        # 'sequence' is the whole matched sequence; 'pairs' may hold only the pairs whose scans are
        # asked for the registration.
        return cls(d['target_robot_id'], d['source_robot_id'],
                   [(int(a), int(b)) for a, b in (d.get('sequence') or d['pairs'])],
                   int(d['length']), float(d['distance']), [int(i) for i in d.get('keyframes_a', [])],
                   [int(i) for i in d.get('keyframes_b', [])], float(d.get('stamp', 0.0)),
                   int(d.get('selection_id', 0)))


@dataclass
class Registration:
    """A registration result: p_target = T p_source (the two robots' map frames)."""
    request_id: int
    target: str
    source: str
    target_keyframe_id: int
    source_keyframe_id: int
    accepted: bool
    T_target_source: Optional[np.ndarray] = None


@dataclass(frozen=True)
class CoordinatorParams:
    min_length: int = 3                       # IsMatchValid: fewer matched keyframes are dropped
    require_accepted_transform: bool = True   # the rough T must pass the pipeline's own checks
    removed_fraction: float = 0.5             # share of pairs inside a removed overlap that drops a sequence
    same_overlap_radius_m: float = 10.0       # matched keyframes this close under T extend the active overlap
    sequence_memory: int = 64                 # matched sequences remembered per pair
    max_keyframes: int = 20000                # key poses remembered per robot
    active_robots: Optional[Tuple[str, ...]] = None   # robots that may be the active agent (None: all)


class Coordinator:
    def __init__(self, robots, conn=ConnectionParams(), active=ActiveMergeParams(), params=CoordinatorParams()):
        self.robots = list(robots)
        self.conn, self.active_params, self.params = conn, active, params
        self._ids = {r: [] for r in self.robots}
        self._positions = {r: [] for r in self.robots}
        self.pose = {r: None for r in self.robots}
        self.sequences = {}        # pair -> OrderedDict(representative -> (sequence, w))
        self.latest = {}           # pair -> (sequence, w)
        self.transforms = {}       # pair -> T_target_source
        self.active = {}           # pair -> ActiveMerge
        self.busy = {}             # robot -> pair
        self.removed = {}          # pair -> [(target keyframe ids, source keyframe ids)]
        self.verified = {}         # pair -> [(target keyframe ids, source keyframe ids, w, T)]: verified, not merged yet
        self.merged = set()
        self.locked = False
        self.events = []

    # Inputs.
    def on_keyframe(self, robot, keyframe_id, position):
        ids = self._ids[robot]
        if ids and keyframe_id <= ids[-1]:
            return
        ids.append(int(keyframe_id))
        self._positions[robot].append([float(v) for v in position])
        if len(ids) > self.params.max_keyframes:
            del ids[0], self._positions[robot][0]

    def on_origin_reset(self, robot, now=0.0):
        """The robot's map frame started again: nothing known about it holds any more."""
        self._ids[robot], self._positions[robot], self.pose[robot] = [], [], None
        for pair in [p for p in set(self.sequences) | set(self.transforms) | set(self.active) if robot in p]:
            if pair in self.active:
                self._finish(pair, False, 'origin_reset', now)
            self.sequences.pop(pair, None)
            self.latest.pop(pair, None)
            self.transforms.pop(pair, None)
            self.verified.pop(pair, None)

    def on_pose(self, robot, position):
        self.pose[robot] = np.asarray(position, dtype=float).reshape(3)

    def track(self, robot):
        return Track(self._ids[robot], self._positions[robot])

    def on_sequence(self, sequence, now):
        """Alg. 1, lines 3-7. Returns (valid, reason, w)."""
        pair = (sequence.target, sequence.source)
        reason = self._invalid_reason(pair, sequence)
        if reason:
            self._emit(now, 'matched_sequence_removed', pair, reason=reason, length=sequence.length)
            return False, reason, 0.0
        w = inner_connection(sequence.distance, sequence.length, self.conn)
        memory = self.sequences.setdefault(pair, OrderedDict())
        memory[sequence.representative] = (sequence, w)
        memory.move_to_end(sequence.representative)
        while len(memory) > self.params.sequence_memory:
            memory.popitem(last=False)
        self.latest[pair] = (sequence, w)
        self._emit(now, 'matched_sequence', pair, w=w, length=sequence.length, distance=sequence.distance,
                   w_thresh=self.conn.w_thresh, selection_id=sequence.selection_id)
        merge = self.active.get(pair)
        if merge is not None:
            if self._belongs(pair, merge, sequence):
                own, other = self._sides(pair, merge.agent, sequence)
                ready = merge.merge_ready
                merge.extend(sequence.distance, sequence.length, own, other, self.track(merge.agent),
                             self.track(merge.other))
                if merge.merge_ready and not ready:
                    self._emit(now, 'inner_connection_reached', pair, agent=merge.agent, w=merge.w)
        elif max(w, self._verified_w(pair, sequence)) < self.conn.w_thresh and self._on_overlap(pair, sequence):
            # A rough transform of this place is known already (an earlier registration); a sequence
            # somewhere else waits for the registration of its own region.
            self._start(pair, sequence, w, now)
        return True, '', w

    def on_registration(self, registration, now):
        """Alg. 1, lines 8-13, as the gate in front of the sub-map merge.

        Returns (action, reason): 'forward' passes the result on unchanged; 'demote' passes it on
        as not accepted (its transform is only the rough transform of ActiveMerge).
        """
        pair = (registration.target, registration.source)
        rough = registration.T_target_source is not None and np.all(np.isfinite(registration.T_target_source))
        if not registration.accepted:
            if rough and not self.params.require_accepted_transform and not self._closed(pair):
                self._rough_transform(pair, registration, now)
            return 'forward', 'registration_rejected'
        if self._closed(pair):
            return 'forward', 'already_merged'
        if not rough:
            return 'demote', 'no_transform'
        entry = self.sequences.get(pair, {}).get((registration.target_keyframe_id, registration.source_keyframe_id))
        if entry is None:
            entry = self.latest.get(pair)
        if entry is None:
            self._emit(now, 'registration_without_sequence', pair, request_id=registration.request_id)
            return 'demote', 'no_matched_sequence'
        sequence, w = entry
        if self._invalid_reason(pair, sequence):
            return 'demote', 'removed_overlap'
        merge = self.active.get(pair)
        if merge is not None and self._belongs(pair, merge, sequence):
            w = max(w, merge.w)        # the overlap being verified, not only its latest sequence
        w = max(w, self._verified_w(pair, sequence))
        if w >= self.conn.w_thresh:
            self.transforms[pair] = np.asarray(registration.T_target_source, dtype=float)
            self._emit(now, 'submap_merge', pair, w=w, length=sequence.length, request_id=registration.request_id)
            return 'forward', 'inner_connection_reached'
        self._rough_transform(pair, registration, now)
        return 'demote', 'inner_connection_below_threshold'

    def on_pair_merged(self, a, b, now=0.0):
        """The sub-maps of a and b were merged."""
        for pair in ((a, b), (b, a)):
            if pair in self.active:
                self._finish(pair, True, 'merged', now)
        if a in self.robots and b in self.robots:
            self.merged.add(tuple(sorted((a, b), key=self.robots.index)))
            self._emit(now, 'merged', (a, b))

    def on_locked(self, now=0.0):
        """The whole team is in one map: no further merging."""
        self.locked = True
        for pair in list(self.active):
            self._finish(pair, True, 'team_map_complete', now)

    def tick(self, now):
        """Advance every ActiveMerge. Returns {robot: waypoint (x, y, z)} for the robots this
        module drives now; every other robot belongs to its exploration planner."""
        waypoints = {}
        for pair, merge in list(self.active.items()):
            pose = self.pose.get(merge.agent)
            if pose is None:
                continue
            before = merge.state
            waypoint = merge.step(now, pose, self.track(merge.agent), self.track(merge.other))
            self._drain(pair, merge, now)
            if merge.done:
                self._release(pair, merge, now)
            else:
                if merge.state != before:
                    self._emit(now, 'state', pair, agent=merge.agent, state=merge.state.value)
                waypoints[merge.agent] = waypoint
        return waypoints

    def status(self):
        out = {'locked': self.locked, 'merged': [list(p) for p in sorted(self.merged)], 'active': []}
        for pair, merge in self.active.items():
            out['active'].append({'pair': list(pair), 'agent': merge.agent, 'state': merge.state.value,
                                  'w': merge.w, 'w_start': merge.w0, 'length': merge.length,
                                  'gain': merge.gain if math.isfinite(merge.gain) else None,
                                  'travelled_m': merge.travelled, 'a_dist': merge.a_dist,
                                  'frame_viewpoints': merge.planned, 'merge_ready': merge.merge_ready})
        return out

    # Internals.
    def _emit(self, now, event, pair, **fields):
        self.events.append(dict(fields, event=event, t=float(now), pair=list(pair)))

    def _drain(self, pair, merge, now):
        for item in merge.events:
            self._emit(now, item.pop('event'), pair, agent=merge.agent, **item)
        merge.events = []

    def _component(self, robot):
        seen, stack = {robot}, [robot]
        while stack:
            node = stack.pop()
            for a, b in self.merged:
                for x, y in ((a, b), (b, a)):
                    if x == node and y not in seen:
                        seen.add(y)
                        stack.append(y)
        return seen

    def _closed(self, pair):
        return self.locked or pair[1] in self._component(pair[0])

    def _invalid_reason(self, pair, sequence):
        if self._closed(pair):
            return 'same_submap'
        if not sequence.pairs or sequence.length < self.params.min_length:
            return 'too_short'
        for a_ids, b_ids in self.removed.get(pair, []):
            inside = sum(1 for a, b in sequence.pairs if a in a_ids and b in b_ids)
            if inside >= self.params.removed_fraction * len(sequence.pairs):
                return 'removed_overlap'
        return ''

    def _verified_w(self, pair, sequence):
        """The inner connection an earlier verification reached for the overlap this sequence shares
        matched pairs with (0 when there is none)."""
        best = 0.0
        for a_ids, b_ids, w, T in self.verified.get(pair, []):
            # The same matched keyframes, or keyframes made later that coincide under the transform
            # the verification ended with (the robots keep driving the verified overlap).
            if any(a in a_ids and b in b_ids for a, b in sequence.pairs) or self._coincide(pair, sequence, T):
                best = max(best, w)
        return best

    def _belongs(self, pair, merge, sequence):
        """The sequence is part of the overlap being verified: it shares matched pairs with it, or
        its matched keyframes coincide under the rough transform."""
        own, other = self._sides(pair, merge.agent, sequence)
        shared = any(a in merge.own_overlap and b in merge.other_overlap for a, b in zip(own, other))
        return shared or self._on_overlap(pair, sequence)

    def positions(self, robot):
        """{keyframe id: position} of a robot's key poses."""
        return dict(zip(self._ids[robot], self._positions[robot]))

    def pairs_on_overlap(self, pair, pairs):
        """The pairs (target id, source id) whose two key poses coincide under the rough transform
        of an overlap being verified (within ``same_overlap_radius_m``); [] without one."""
        T = self.transforms.get(pair)
        if T is None or pair not in self.active:
            return []
        target, source = self.positions(pair[0]), self.positions(pair[1])
        known = [(int(a), int(b)) for a, b in pairs if int(a) in target and int(b) in source]
        if not known:
            return []
        gaps = np.asarray([target[a] for a, _ in known]) - transform_points(T, [source[b] for _, b in known])
        near = np.linalg.norm(gaps[:, :2], axis=1) <= self.params.same_overlap_radius_m
        return [p for p, keep in zip(known, near) if keep]

    def _on_overlap(self, pair, sequence):
        """The matched keyframes coincide under the rough transform of the pair: the sequence is
        the overlap being verified (its new part, matched while the agent follows the other)."""
        return self._coincide(pair, sequence, self.transforms.get(pair))

    def _coincide(self, pair, sequence, T):
        if T is None:
            return False
        target = dict(zip(self._ids[pair[0]], self._positions[pair[0]]))
        source = dict(zip(self._ids[pair[1]], self._positions[pair[1]]))
        known = [(target[a], source[b]) for a, b in sequence.pairs if a in target and b in source]
        if not known:
            return False
        gaps = np.asarray([k[0] for k in known]) - transform_points(T, [k[1] for k in known])
        return float(np.median(np.linalg.norm(gaps[:, :2], axis=1))) <= self.params.same_overlap_radius_m

    @staticmethod
    def _sides(pair, agent, sequence):
        a = [p[0] for p in sequence.pairs]
        b = [p[1] for p in sequence.pairs]
        return (a, b) if agent == pair[0] else (b, a)

    def _rough_transform(self, pair, registration, now):
        T = np.asarray(registration.T_target_source, dtype=float).reshape(4, 4)
        entry = self.sequences.get(pair, {}).get((registration.target_keyframe_id, registration.source_keyframe_id))
        if entry is None:
            entry = self.latest.get(pair)
        merge = self.active.get(pair)
        if merge is not None:
            # Only a registration of the overlap being verified moves its targets.
            if entry is None or self._belongs(pair, merge, entry[0]):
                self.transforms[pair] = T
                merge.update_transform(T if merge.agent == pair[0] else invert(T))
            return
        self.transforms[pair] = T
        if (entry is not None and max(entry[1], self._verified_w(pair, entry[0])) < self.conn.w_thresh
                and not self._invalid_reason(pair, entry[0])):
            self._start(pair, entry[0], entry[1], now)

    def _distance_to_overlap(self, pair, agent, sequence):
        pose, track = self.pose.get(agent), self.track(agent)
        if pose is None:
            return math.inf
        own, other = self._sides(pair, agent, sequence)
        _, length = path_to_overlap(track.positions, pose, track.indices(own), self.active_params.link_radius_m)
        if math.isfinite(length):
            return length
        T = self.transforms[pair] if agent == pair[0] else invert(self.transforms[pair])
        other_track = self.track(pair[1] if agent == pair[0] else pair[0])
        points = transform_points(T, other_track.positions[other_track.indices(other)])
        return float(np.linalg.norm(points - pose, axis=1).min()) if len(points) else math.inf

    def _start(self, pair, sequence, w, now):
        """ActiveMerge(T, dist): pick the agent closer to the overlap."""
        if pair in self.active or pair not in self.transforms:
            return
        distances = {agent: self._distance_to_overlap(pair, agent, sequence) for agent in pair}
        free = [agent for agent in pair if agent not in self.busy and math.isfinite(distances[agent]) and
                (self.params.active_robots is None or agent in self.params.active_robots)]
        if not free:
            self._emit(now, 'active_merge_waiting', pair,
                       distance_to_overlap_m={k: (v if math.isfinite(v) else None) for k, v in distances.items()})
            return
        agent = min(free, key=lambda r: (distances[r], pair.index(r)))
        other = pair[1] if agent == pair[0] else pair[0]
        own_ids, other_ids = self._sides(pair, agent, sequence)
        T = self.transforms[pair] if agent == pair[0] else invert(self.transforms[pair])
        self.active[pair] = ActiveMerge(agent, other, T, w, sequence.distance, sequence.length, own_ids, other_ids,
                                        now, self.conn, self.active_params)
        self.busy[agent] = pair
        self._emit(now, 'active_merge_assigned', pair, agent=agent, w=w, length=sequence.length,
                   distance_to_overlap_m={k: (v if math.isfinite(v) else None) for k, v in distances.items()})

    def _finish(self, pair, merged, reason, now):
        merge = self.active[pair]
        merge.finish(merged, reason)
        self._drain(pair, merge, now)
        self._release(pair, merge, now)

    def _release(self, pair, merge, now):
        target_ids = merge.own_overlap if merge.agent == pair[0] else merge.other_overlap
        source_ids = merge.other_overlap if merge.agent == pair[0] else merge.own_overlap
        if merge.state == State.INVALID and merge.merge_ready and merge.reason not in ('origin_reset',):
            # The inner connection was reached, but no registration of the overlap passed the
            # pipeline's checks before the verification gain fell below its threshold: the overlap stays, verified, and the next
            # accepted registration of it is merged without another verification.
            self.verified.setdefault(pair, []).append((set(target_ids), set(source_ids), merge.w, self.transforms.get(pair)))
            self._emit(now, 'overlap_verified_not_merged', pair, agent=merge.agent, reason=merge.reason, w=merge.w,
                       w_start=merge.w0, travelled_m=merge.travelled)
        elif merge.state == State.INVALID and merge.reason not in ('origin_reset',):
            # The inner connection is labelled invalid (Sec. IV-B): Alg. 1 drops its sequences from now on.
            self.removed.setdefault(pair, []).append((set(target_ids), set(source_ids)))
            self.transforms.pop(pair, None)
            self.sequences.pop(pair, None)
            self.latest.pop(pair, None)
            self._emit(now, 'invalid_overlap', pair, agent=merge.agent, reason=merge.reason, w=merge.w,
                       w_start=merge.w0, gain=merge.gain if math.isfinite(merge.gain) else None,
                       travelled_m=merge.travelled)
        self.active.pop(pair, None)
        self.busy.pop(merge.agent, None)
