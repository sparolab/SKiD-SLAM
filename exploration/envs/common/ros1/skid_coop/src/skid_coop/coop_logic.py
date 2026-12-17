"""One robot's view of the cooperative stage of the GBPlanner family, without ROS.

The merge mode of the source stack's central relay (skid_exploration/scripts/gbplanner_coop_team.py, 8cd9999),
restricted to one robot: the team is what this robot's own map merge holds, and the transforms are this robot's own.
The ROS 1 node (scripts/coop_view.py) is a thin wrapper; a ROS 2 node can wrap the same class.

  joined   this robot's merge state holds a frame for at least one teammate (one-way, as in the source stack). A teammate is
           joined, in this robot's view, from the first state that holds its frame.
  rule 1   teammate-known voxels give no gain: the teammates' known cells (as they announced them, in their own frame)
           are buffered from t = 0; when a teammate joins, all of its cells so far are handed to the planner at once,
           later ones as they come. The planner places them with mate_frame.
  rule 2   who arrives sooner: a joined teammate's announced pose, mapped into this robot's frame with this robot's
           own transform; its announced speed is passed on.
  mode     on       frames, cells and poses are passed on;
           release  joined in the same way, nothing passed on (the comparison).

Every method returns a list of outputs (namedtuples below); the wrapper publishes them in order.
"""
import collections
import math

import numpy as np

# /<robot>/coop/joined (latched)
Joined = collections.namedtuple('Joined', 'value')
# /<robot>/skid/mates/<mate>/joined (latched)
MateJoined = collections.namedtuple('MateJoined', 'mate value')
# /<robot>/gbplanner/coop/mate_frame: header.frame_id = mate_frame, child_frame_id = own_frame,
# T = mate's frame <- this robot's frame (4x4)
MateFrame = collections.namedtuple('MateFrame', 'mate mate_frame own_frame T stamp')
# /<robot>/gbplanner/coop/team_known: N x 4 float32 (x y z cell) in frame (the teammate's frame)
TeamKnown = collections.namedtuple('TeamKnown', 'mate frame points stamp')
# /<robot>/gbplanner/coop/mate: header.frame_id = own_frame, child_frame_id = mate_frame, position in own frame,
# twist.linear.x = speed
MatePose = collections.namedtuple('MatePose', 'mate own_frame mate_frame position speed stamp')


def matrix_of(rotation, translation):
    """4x4 of a quaternion (x, y, z, w) and a translation (x, y, z) (any objects with those attributes)."""
    x, y, z, w = rotation.x, rotation.y, rotation.z, rotation.w
    n = math.sqrt(x * x + y * y + z * z + w * w) or 1.0
    x, y, z, w = x / n, y / n, z / n, w / n
    T = np.eye(4)
    T[:3, :3] = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                 [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                 [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
    T[:3, 3] = [translation.x, translation.y, translation.z]
    return T


def quaternion_of(R):
    """(x, y, z, w) of a rotation matrix."""
    trace = R[0, 0] + R[1, 1] + R[2, 2]
    if trace > 0:
        s = 2.0 * math.sqrt(trace + 1.0)
        return ((R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s, 0.25 * s)
    i = int(np.argmax([R[0, 0], R[1, 1], R[2, 2]]))
    j, k = (i + 1) % 3, (i + 2) % 3
    s = 2.0 * math.sqrt(max(1e-12, 1.0 + R[i, i] - R[j, j] - R[k, k]))
    q = [0.0, 0.0, 0.0, 0.0]
    q[i] = 0.25 * s
    q[j] = (R[j, i] + R[i, j]) / s
    q[k] = (R[k, i] + R[i, k]) / s
    q[3] = (R[k, j] - R[j, k]) / s
    return tuple(q)


def frames_of_state(robot, aligned_robots, transforms):
    """This robot's frame <- each teammate's frame, from a merge state (CommergeMapMergeState fields).

    The contract is anchor = this robot, transforms = T(robot/map <- mate/map). If the state also lists this robot
    with a transform other than the identity (a state in another anchor's frame), it is taken out:
    T(robot <- mate) = T(anchor <- robot)^-1 T(anchor <- mate). A state whose lists differ in length holds nothing.
    """
    if len(aligned_robots) != len(transforms):
        return {}
    common = dict(zip(aligned_robots, transforms))
    own = common.pop(robot, None)
    if own is None:
        return {r: np.asarray(T, float) for r, T in common.items()}
    inv = np.linalg.inv(own)
    return {r: inv @ np.asarray(T, float) for r, T in common.items()}


class Mate(object):
    def __init__(self, robot):
        self.robot = robot
        self.frame = None            # the teammate planner's frame name (from its announcements)
        self.state_frame = None      # its frame name in this robot's merge state (fallback)
        self.speed = 0.0
        self.own_from_mate = None    # 4x4 this robot's frame <- teammate's frame, from this robot's merge
        self.joined = False
        self.joined_at = None
        self.known = []              # announcements before the join (N x 4 arrays)
        self.known_cells = 0         # all announced cells (log)

    def frame_name(self):
        return self.frame or self.state_frame or '%s/map' % self.robot


class CoopView(object):
    def __init__(self, robot, mates, mode='on', period_s=2.0, own_frame=None):
        if mode not in ('on', 'release'):
            raise ValueError('mode=%s; expected on or release' % mode)
        self.robot = robot
        self.mode = mode
        self.period = float(period_s)
        self.own_frame = own_frame        # this planner's frame; from its announcements when None
        self.mates = {m: Mate(m) for m in mates if m != robot}
        self.joined = False
        self.joined_at = None
        self.frames = {}                  # latest merge: mate -> 4x4 own <- mate
        self.state_frames = {}
        self.frame_sent = None
        self.events = []                  # log events (dicts), taken by the wrapper

    def own_frame_name(self):
        return self.own_frame or '%s/map' % self.robot

    def initial(self):
        """Outputs at start: nobody joined (latched False)."""
        return [Joined(False)] + [MateJoined(m, False) for m in sorted(self.mates)]

    # ---- inputs ----
    def on_merge(self, aligned_robots, transforms, local_map_frames=()):
        """This robot's own merge state; applied at the next tick (as the central node did)."""
        self.frames = frames_of_state(self.robot, list(aligned_robots), list(transforms))
        if len(local_map_frames) == len(aligned_robots):
            self.state_frames = {r: f for r, f in zip(aligned_robots, local_map_frames) if f}
        return []

    def on_own_known(self, frame):
        """This planner announced cells (the wrapper forwards the message itself to the outbox)."""
        self.own_frame = self.own_frame or frame or None
        return []

    def on_own_self(self, frame):
        self.own_frame = self.own_frame or frame or None
        return []

    def on_mate_known(self, mate, points, frame, stamp):
        """A teammate's announcement as received over the link: N x 4 (x y z cell), its frame."""
        m = self.mates.get(mate)
        if m is None or not len(points):
            return []
        m.frame = m.frame or frame or None
        m.known_cells += len(points)
        if self.mode != 'on':      # release: nothing is passed on, so nothing is kept
            return []
        if not m.joined:
            m.known.append(np.asarray(points, np.float32))
            return []
        return [TeamKnown(mate, m.frame_name(), np.asarray(points, np.float32), stamp)]

    def on_mate_self(self, mate, frame, position, speed, stamp):
        """A teammate's pose (in its own frame) and speed as received over the link."""
        m = self.mates.get(mate)
        if m is None:
            return []
        m.frame = m.frame or frame or None
        m.speed = float(speed)
        if self.mode != 'on' or not m.joined:
            return []
        q = m.own_from_mate @ np.array([position[0], position[1], position[2], 1.0])
        return [MatePose(mate, self.own_frame_name(), m.frame_name(), (q[0], q[1], q[2]), m.speed, stamp)]

    # ---- the view ----
    def tick(self, now):
        out = []
        new = []
        for r, m in sorted(self.mates.items()):
            if r in self.frames:
                m.own_from_mate = self.frames[r]   # also when the merge refines it later
                if r in self.state_frames:
                    m.state_frame = self.state_frames[r]
                if not m.joined:
                    m.joined, m.joined_at = True, now
                    new.append(m)
        for m in new:
            out.append(MateJoined(m.robot, True))
            self.events.append({'event': 'mate_joined', 'robot': self.robot, 'mate': m.robot, 'stamp_s': now,
                                'frame': m.frame_name(), 'own_from_mate': m.own_from_mate.tolist(),
                                'known_cells': m.known_cells})
        if new and not self.joined:
            self.joined, self.joined_at = True, now
            out.append(Joined(True))
            self.events.append({'event': 'joined', 'robot': self.robot, 'stamp_s': now,
                                'mates': sorted(m.robot for m in new)})
        if self.mode != 'on':
            return out
        ready = [m for _, m in sorted(self.mates.items()) if m.joined]
        if ready and (new or self.frame_sent is None or now - self.frame_sent >= self.period):
            self.frame_sent = now
            for m in ready:
                if m.robot not in self.frames:   # dropped by the merge: the planner keeps the last frame
                    continue
                out.append(MateFrame(m.robot, m.frame_name(), self.own_frame_name(),
                                     np.linalg.inv(m.own_from_mate), now))   # mate's frame <- own frame
        # What a new teammate announced before the join, all at once.
        for m in new:
            if m.known:
                out.append(TeamKnown(m.robot, m.frame_name(), np.concatenate(m.known), now))
            m.known = []
        return out
