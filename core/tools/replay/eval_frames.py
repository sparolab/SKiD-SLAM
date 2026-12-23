"""Ground truth for merge evaluation, in the LiDAR frame (SE(3)).

A robot's odometry and keyframe poses are the pose of its LiDAR reference (gt_odom_bridge.py /
aerial_gt_odom_bridge add the mount to the Gazebo model pose), while gt_lio_diag.jsonl's "gt" is the Gazebo model
(base) pose. The world pose of a robot's odometry frame is therefore

    W = GT_base(t0) * M * odom(t0)^-1          (SE(3), M = model -> LiDAR mount)

at the first record that has both. The older evaluation (SE(2) of GT * SE(2) of odometry^-1, as in skid_replay's
origins) leaves M out: for the ANYmal that puts every pair transform 0.25 m off in xy (its LiDAR is 0.25 m ahead of
the base), for the drone/Scout 0.2-0.7 m off in z.

Mounts (x, y, z of the LiDAR reference in the model frame): robot.launch sensor_offset_x / model_sensor_z,
which match the URDFs (anymal_c.urdf.xacro: base -> base_link 0.25 0 -0.0377, base_link -> LiDAR 0 0 0.4877;
official_scout_os1_64.urdf.xacro: base_link -> LiDAR 0 0 0.4877; drone.urdf.xacro: aerial_lidar_reference_joint
0 0 -0.20). The platform per robot comes from the run's scene_profile_env.txt (SKID_R<n>_PLATFORM); --mount robotN=x,y,z overrides.

Used by m2_summary.py and merge_eval.py; evaluation only (the replay's own placement for RSSI is unchanged)."""
import json
import math
import os

import numpy as np
from scipy.spatial.transform import Rotation

MOUNT = {
    "scout": (0.0, 0.0, 0.4877),
    "husky": (0.0, 0.0, 0.4877),
    "anymal_c": (0.25, 0.0, 0.45),
    "go1": (0.15, 0.0, 0.12),
    "drone": (0.0, 0.0, -0.20),        # aerial mode; planar mode -0.12 (see mounts())
}


def _matrix(rotation):
    """Rotation matrix; SciPy before 1.4 (ROS Noetic's) names it as_dcm."""
    return rotation.as_matrix() if hasattr(rotation, "as_matrix") else rotation.as_dcm()


def pose6(v):
    """x y z roll pitch yaw (deg, as gt_lio_diag.jsonl) -> 4x4"""
    T = np.eye(4)
    T[:3, :3] = _matrix(Rotation.from_euler("xyz", v[3:6], degrees=True))
    T[:3, 3] = v[:3]
    return T


def run_env(run):
    env = {}
    for name in ("scene_profile_env.txt", "runtime_env.txt"):
        p = os.path.join(run, name)
        if os.path.exists(p):
            for line in open(p):
                if "=" in line:
                    k, v = line.strip().split("=", 1)
                    env.setdefault(k, v)
    return env


def platforms(run):
    env = run_env(run)
    out = {}
    for n in (1, 2, 3, 4):
        v = env.get("SKID_R%d_PLATFORM" % n)
        if v:
            out["robot%d" % n] = v
    return out


def mounts(run, overrides=None):
    plat = platforms(run)
    env = run_env(run)
    m = {r: np.array(MOUNT[p]) for r, p in plat.items() if p in MOUNT}
    if env.get("SKID_DRONE_MODE", "planar") != "aerial":
        m.update({r: np.array((0.0, 0.0, -0.12)) for r, p in plat.items() if p == "drone"})
    for item in overrides or []:
        r, xyz = item.split("=")
        m[r] = np.array([float(x) for x in xyz.split(",")])
    return m


def first_records(run, robots):
    """GT and odometry 6-vectors of each robot at its first record with both"""
    out = {}
    for line in open(os.path.join(run, "gt_lio_diag.jsonl")):
        try:
            r = json.loads(line)
        except ValueError:
            continue
        for rb in robots:
            if rb not in out and rb in r.get("gt", {}) and rb in r.get("lio", {}):
                out[rb] = (r["gt"][rb], r["lio"][rb], r["t"])
        if len(out) == len(robots):
            break
    return out


def world_from_odom(run, robots=("robot1", "robot2", "robot3"), overrides=None):
    """new: SE(3), GT at the LiDAR mount"""
    M = mounts(run, overrides)
    W = {}
    for rb, (g, l, _) in first_records(run, robots).items():
        S = np.eye(4)
        if rb not in M:
            raise KeyError("no LiDAR mount known for %s in %s (give --mount)" % (rb, run))
        S[:3, 3] = M[rb]
        W[rb] = pose6(g) @ S @ np.linalg.inv(pose6(l))
    return W


def world_from_odom_old(run, robots=("robot1", "robot2", "robot3")):
    """old: SE(2) of GT * SE(2) of odometry^-1 + z offset (skid_replay origins / the exploration framework's summarize.py)"""
    W = {}
    for rb, (g, l, _) in first_records(run, robots).items():
        th = math.radians(g[5] - l[5])
        c, s = math.cos(th), math.sin(th)
        T = np.eye(4)
        T[:2, :2] = [[c, -s], [s, c]]
        T[0, 3] = g[0] - (c * l[0] - s * l[1])
        T[1, 3] = g[1] - (s * l[0] + c * l[1])
        T[2, 3] = g[2] - l[2]
        W[rb] = T
    return W


def gt_pair(W, a, b):
    """robot b's odometry frame in robot a's"""
    return np.linalg.inv(W[a]) @ W[b]


def error(T_gt, T):
    """xy (m), |yaw| (deg), 3D translation (m), rotation angle (deg) of T against T_gt"""
    D = np.linalg.inv(T_gt) @ T
    ang = math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(D[:3, :3]) - 1) / 2))))
    return (float(np.linalg.norm(D[:2, 3])), abs(math.degrees(math.atan2(D[1, 0], D[0, 0]))),
            float(np.linalg.norm(D[:3, 3])), ang)


def pose6_rad(p):
    """x y z roll pitch yaw (rad, as SKiD's Pose6D json) -> 4x4"""
    T = np.eye(4)
    T[:3, :3] = _matrix(Rotation.from_euler("xyz", p[3:6]))
    T[:3, 3] = p[:3]
    return T
