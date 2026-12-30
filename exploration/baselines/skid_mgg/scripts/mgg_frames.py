"""Teammate transforms for MGGPlanner, without ROS (mgg_frames_bridge.py is the node).

A transform is (R, t), a 3x3 rotation and a translation: T_a_from_b maps a point given in frame b to frame a,
p_a = R p_b + t. Each robot runs MGGPlanner in its own frame <robot>/map. The planner needs, per teammate,
T_self_from_mate = T_common_from_self^-1 T_common_from_mate, the common frame being the world (gt) or the merge
server's common frame (merge).
"""
import math

import numpy as np


def rotation_of(x, y, z, w):
    """Rotation matrix of a quaternion (x, y, z, w); normalised first."""
    n = math.sqrt(x * x + y * y + z * z + w * w)
    if n < 1e-12:
        raise ValueError('zero quaternion')
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def quaternion_of(R):
    """Quaternion (x, y, z, w) of a rotation matrix, w >= 0."""
    m = np.asarray(R, dtype=float)
    tr = m[0, 0] + m[1, 1] + m[2, 2]
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        w, x, y, z = 0.25 * s, (m[2, 1] - m[1, 2]) / s, (m[0, 2] - m[2, 0]) / s, (m[1, 0] - m[0, 1]) / s
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = math.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2]) * 2
        w, x, y, z = (m[2, 1] - m[1, 2]) / s, 0.25 * s, (m[0, 1] + m[1, 0]) / s, (m[0, 2] + m[2, 0]) / s
    elif m[1, 1] > m[2, 2]:
        s = math.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2]) * 2
        w, x, y, z = (m[0, 2] - m[2, 0]) / s, (m[0, 1] + m[1, 0]) / s, 0.25 * s, (m[1, 2] + m[2, 1]) / s
    else:
        s = math.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1]) * 2
        w, x, y, z = (m[1, 0] - m[0, 1]) / s, (m[0, 2] + m[2, 0]) / s, (m[1, 2] + m[2, 1]) / s, 0.25 * s
    q = np.array([x, y, z, w])
    q /= np.linalg.norm(q)
    return tuple(-q if q[3] < 0 else q)


def compose(a, b):
    """a * b."""
    return a[0] @ b[0], a[0] @ b[1] + a[1]


def inverse(a):
    return a[0].T, -a[0].T @ a[1]


def relative(common_from_self, common_from_mate):
    """T_self_from_mate from the two robots' transforms into one common frame."""
    return compose(inverse(common_from_self), common_from_mate)


def angle_between(Ra, Rb):
    """Rotation angle of Ra^T Rb, rad."""
    c = (np.trace(Ra.T @ Rb) - 1.0) / 2.0
    return math.acos(max(-1.0, min(1.0, c)))


def mean_transform(transforms):
    """Mean of rigid transforms: chordal mean of the rotations (projected to SO(3)), mean of the translations.
    Returns (R, t, spread_m, spread_rad): the largest distance of a sample from the mean."""
    if not transforms:
        raise ValueError('no transforms')
    U, _, Vt = np.linalg.svd(sum(R for R, _ in transforms))
    R = U @ np.diag([1.0, 1.0, np.linalg.det(U @ Vt)]) @ Vt
    t = np.mean([t for _, t in transforms], axis=0)
    spread_m = max(float(np.linalg.norm(ti - t)) for _, ti in transforms)
    spread_rad = max(angle_between(R, Ri) for Ri, _ in transforms)
    return R, t, spread_m, spread_rad


class WorldFromMap:
    """T_world_from_<robot>/map from ground truth (SKID_MGG_FRAMES=gt), estimated once as in HEHA-Oracle: pairs of the
    sensor pose in the world (Gazebo model pose with the sensor mount offset) and the robot's odometry (the sensor
    pose in <robot>/map); each gives T_world_from_map = T_world_from_sensor T_map_from_sensor^-1. `needed` pairs within
    max_spread_m / max_spread_deg of their mean give the estimate; otherwise (the robot moved or settled) they are
    dropped and collection starts again."""

    def __init__(self, mount, needed=20, max_spread_m=0.05, max_spread_deg=0.5):
        self.mount = np.asarray(mount, dtype=float)  # sensor origin in the model frame
        self.needed = int(needed)
        self.max_spread_m = float(max_spread_m)
        self.max_spread_rad = math.radians(float(max_spread_deg))
        self.samples = []
        self.result = None

    def add(self, model_R, model_p, odom_R, odom_p):
        """One pair; returns the estimate (R, t) once there is one, else None."""
        if self.result is not None:
            return self.result
        world_from_sensor = (np.asarray(model_R, float), np.asarray(model_p, float) + np.asarray(model_R) @ self.mount)
        map_from_sensor = (np.asarray(odom_R, float), np.asarray(odom_p, float))
        self.samples.append(compose(world_from_sensor, inverse(map_from_sensor)))
        if len(self.samples) < self.needed:
            return None
        R, t, spread_m, spread_rad = mean_transform(self.samples)
        self.samples = []
        if spread_m > self.max_spread_m or spread_rad > self.max_spread_rad:
            return None
        self.result = (R, t)
        return self.result


class StartFrames:
    """The frames of SKID_MGG_FRAMES=gt: knowledge of the start, not messages of the run. A robot's transform is taken
    the first time it is given and is never replaced, whatever arrives later."""

    def __init__(self):
        self.frames = {}

    def give(self, robot, T):
        """True when this is the robot's first transform (kept); False when it already has one (ignored)."""
        if robot in self.frames:
            return False
        self.frames[robot] = T
        return True


def teammate_transforms(robot, common_from_local):
    """{mate: T_self_from_mate} for every other robot with a transform into the common frame; {} while `robot` has
    none (it is not aligned yet: every teammate is absent)."""
    if robot not in common_from_local:
        return {}
    own = common_from_local[robot]
    return {mate: relative(own, T) for mate, T in common_from_local.items() if mate != robot}


def robot_list(text):
    return [r.strip() for r in str(text).split(',') if r.strip()]
