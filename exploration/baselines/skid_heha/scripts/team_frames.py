"""The team frame of HEHA from a robot's own merge state (SKID_HEHA_FRAMES=merge), without ROS.

Each robot's merging node publishes /<robot>/skid/map_merge/state: the robot itself with the identity and every
teammate it has aligned, as T_self_from_mate. HEHA's team frame is the server robot's map (the robot the team HEHA
runs on). A robot is in the team frame once its own state has the server; every teammate in that state is then known
in the team frame too:  T_team_from_mate = inverse(T_self_from_server) * T_self_from_mate.
A transform is (R, t) with numpy arrays: p_to = R p_from + t.
"""
import numpy as np


def inverse(T):
    R, t = T
    return R.T, -R.T @ t


def compose(A, B):
    """A after B."""
    return A[0] @ B[0], A[0] @ B[1] + A[1]


def in_team_frame(robot, server, self_from):
    """self_from: {mate: T_self_from_mate} of robot's own merge state (may or may not hold robot itself).
    Returns {name: T_team_from_name} for robot and every mate of the state; {} while the server is not aligned.
    The server's own frame is the team frame: it is always in it, whatever its state holds."""
    rows = dict(self_from)
    rows[robot] = (np.eye(3), np.zeros(3))
    if server not in rows:
        return {}
    team_from_self = inverse(rows[server])
    return {name: compose(team_from_self, T) for name, T in rows.items()}
