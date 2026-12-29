"""Rigid transforms and the merge animation of the server view (no ROS, no Rerun).

A pose is (t, q): translation (3,) and unit quaternion (x, y, z, w), the transform parent_from_child.

The server view draws every robot's map in that robot's own local frame (robotN/map). Before the merge server
aligns a robot, its local frame sits at the view origin, so all maps start overlapping at (0, 0, 0): that is all
the server knows. When the map frame manager publishes a robot as aligned (CommergeMapMergeState:
transforms_common_from_local), the robot's display transform moves from where it is drawn to its aligned pose
in `duration` seconds of simulated time (translation interpolated, rotation slerped). The view frame is fixed
by the first robot drawn at an aligned pose: the anchor robot when it is aligned, so the anchor's map does not
move and the others come to it.
"""
import math

import numpy as np

IDENTITY = (np.zeros(3), np.array([0.0, 0.0, 0.0, 1.0]))


def normalized(q):
    q = np.asarray(q, dtype=float)
    n = float(np.linalg.norm(q))
    if not math.isfinite(n) or n < 1e-12:
        raise ValueError('quaternion has no direction')
    q = q / n
    return q if q[3] >= 0 else -q


def quat_multiply(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return np.array([aw * bx + ax * bw + ay * bz - az * by,
                     aw * by - ax * bz + ay * bw + az * bx,
                     aw * bz + ax * by - ay * bx + az * bw,
                     aw * bw - ax * bx - ay * by - az * bz])


def quat_conjugate(q):
    return np.array([-q[0], -q[1], -q[2], q[3]])


def rotate(q, v):
    """Rotate vectors v (..., 3) by q."""
    v = np.asarray(v, dtype=float)
    u = np.asarray(q[:3], dtype=float)
    w = float(q[3])
    t = 2.0 * np.cross(u, v)
    return v + w * t + np.cross(u, t)


def rotation_matrix(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def compose(a, b):
    """a * b (a = parent_from_mid, b = mid_from_child)."""
    return (a[0] + rotate(a[1], b[0]), normalized(quat_multiply(a[1], b[1])))


def inverse(a):
    qi = quat_conjugate(a[1])
    return (-rotate(qi, a[0]), qi)


def apply(a, points):
    return rotate(a[1], points) + a[0]


def quat_from_rpy(roll, pitch, yaw):
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return normalized([sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
                       cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy])


def yaw_of(q):
    x, y, z, w = q
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def slerp(q0, q1, s):
    q0, q1 = normalized(q0), normalized(q1)
    d = float(np.dot(q0, q1))
    if d < 0:
        q1, d = -q1, -d
    if d > 0.9995:
        return normalized(q0 + s * (q1 - q0))
    theta = math.acos(min(1.0, d))
    return normalized((math.sin((1 - s) * theta) * q0 + math.sin(s * theta) * q1) / math.sin(theta))


def interpolate(a, b, s):
    s = min(1.0, max(0.0, s))
    return (a[0] + s * (b[0] - a[0]), slerp(a[1], b[1], s))


def ease(s):
    """Smooth start and stop (smoothstep) of the animation parameter."""
    s = min(1.0, max(0.0, s))
    return s * s * (3 - 2 * s)


def distance(a, b):
    """(translation m, rotation rad) between two poses."""
    d = float(np.linalg.norm(a[0] - b[0]))
    dot = abs(float(np.dot(normalized(a[1]), normalized(b[1]))))
    return d, 2 * math.acos(min(1.0, dot))


def quat_from_matrix(m):
    """(x, y, z, w) of a 3 x 3 rotation matrix."""
    m = np.asarray(m, dtype=float)
    trace = m[0, 0] + m[1, 1] + m[2, 2]
    if trace > 0:
        s = 2.0 * math.sqrt(trace + 1.0)
        q = [(m[2, 1] - m[1, 2]) / s, (m[0, 2] - m[2, 0]) / s, (m[1, 0] - m[0, 1]) / s, 0.25 * s]
    else:
        i = int(np.argmax([m[0, 0], m[1, 1], m[2, 2]]))
        j, k = (i + 1) % 3, (i + 2) % 3
        s = 2.0 * math.sqrt(1.0 + m[i, i] - m[j, j] - m[k, k])
        q = [0.0, 0.0, 0.0, (m[k, j] - m[j, k]) / s]
        q[i] = 0.25 * s
        q[j] = (m[j, i] + m[i, j]) / s
        q[k] = (m[k, i] + m[i, k]) / s
    return normalized(q)


def chase_camera(target, heading, back, up, ahead=0.0):
    """Pose of a camera `back` metres behind `target` along `heading` (yaw, rad) and `up` metres above it,
    looking at the point `ahead` metres in front of the target, in the camera convention x right, y down,
    z forward (Rerun's Pinhole default)."""
    target = np.asarray(target, dtype=float)
    direction = np.array([math.cos(heading), math.sin(heading), 0.0])
    eye = target - back * direction + [0.0, 0.0, up]
    look_at = target + ahead * direction
    forward = (look_at - eye) / np.linalg.norm(look_at - eye)
    right = np.cross(forward, [0.0, 0.0, 1.0])
    right /= np.linalg.norm(right)
    down = np.cross(forward, right)
    return eye, quat_from_matrix(np.column_stack([right, down, forward]))


def follow_angle(previous, angle, gain):
    """One step of a low-pass filter on an angle (the short way round)."""
    if previous is None:
        return angle
    return previous + gain * math.atan2(math.sin(angle - previous), math.cos(angle - previous))


class MergeAnimator:
    """Display transforms (view_from_local) of the robots' local frames in the server view."""

    def __init__(self, robots, duration=1.5, move_threshold_m=0.05, move_threshold_rad=0.01):
        self.robots = list(robots)
        self.duration = float(duration)
        self.thresholds = (move_threshold_m, move_threshold_rad)
        # robot -> (start time, from pose, to pose)
        self._motion = {r: (None, IDENTITY, IDENTITY) for r in self.robots}
        self._aligned = set()
        self._view_from_common = None

    def pose(self, robot, t):
        start, a, b = self._motion[robot]
        if start is None or self.duration <= 0:
            return b
        return interpolate(a, b, ease((t - start) / self.duration))

    def moving(self, robot, t):
        start = self._motion[robot][0]
        return start is not None and t < start + self.duration

    def aligned(self, robot, t):
        """Drawn at its aligned pose (aligned and its animation finished)."""
        return robot in self._aligned and not self.moving(robot, t)

    def update(self, t, anchor, common_from_local):
        """New state of the frame manager at simulated time t. Returns the robots whose animation starts now."""
        known = {r: p for r, p in common_from_local.items() if r in self._motion}
        started = []
        for robot in sorted(self._aligned - set(known)):
            # no longer aligned (origin reset): back to the view origin
            self._start(robot, t, IDENTITY)
            started.append(robot)
        self._aligned = set(known)
        if not known:
            self._view_from_common = None
            return started
        if self._view_from_common is None:
            fixed = anchor if anchor in known else sorted(known)[0]
            # the fixed robot keeps the pose it is drawn at now
            self._view_from_common = compose(self.pose(fixed, t), inverse(known[fixed]))
        for robot in sorted(known):
            target = compose(self._view_from_common, known[robot])
            moved = distance(target, self._motion[robot][2])
            if moved[0] > self.thresholds[0] or moved[1] > self.thresholds[1]:
                self._start(robot, t, target)
                started.append(robot)
        return started

    def _start(self, robot, t, target):
        self._motion[robot] = (t, self.pose(robot, t), target)
