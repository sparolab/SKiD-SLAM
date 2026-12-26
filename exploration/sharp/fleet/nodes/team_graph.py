#!/usr/bin/env python3
"""ROS 2 (Jazzy): one pose graph over the keyframes of all robots (pose_graph.py), on top of SKiD-SLAM's map fusion.

Map fusion finds the loops between robots and estimates one transform per pair; this node moves the keyframes themselves, so that a
teammate that walks along a robot's track also straightens that track, and gives the covariance of every keyframe.
in:  <robot>/skid_slam/mapping/cloud_info  keyframe poses (odometry) and indices, every robot
     <robot>/context/held_loops            loops map fusion holds (mapfusion.publish_held_loops: true), every robot
out: team_graph (JSON, latched): {"frame": first robot, "robots": {name: {"correction": [x y z qx qy qz qw] odometry frame -> team
     frame at its last keyframe, "sigma": [m, m, rad] of that keyframe (x, y, yaw in its own axes), "track": [[index, x, y, z], ...],
     "corrections": [[index, x y z qx qy qz qw], ...] the same for every keyframe: what the robot mapped there moves with it}}}
     A robot is in it once enough loops connect it with the first robot (directly or over another robot).
Every robot can run its own instance: all of them see the same messages and solve the same graph; there is no server."""
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, HERE)
from pose_graph import covariance, inv, log3, optimise  # noqa: E402


def matrix(x, y, z, roll, pitch, yaw):
    cr, sr, cp, sp, cy, sy = np.cos(roll), np.sin(roll), np.cos(pitch), np.sin(pitch), np.cos(yaw), np.sin(yaw)
    T = np.eye(4)
    T[:3, :3] = [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                 [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr], [-sp, cp * sr, cp * cr]]
    T[:3, 3] = x, y, z
    return T


def quaternion(R):
    w = np.sqrt(max(0.0, 1 + np.trace(R))) / 2
    v = np.sqrt(np.maximum(0.0, 1 + 2 * np.diag(R) - np.trace(R))) / 2
    v = np.copysign(v, [R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    q = np.r_[v, w]
    return q / np.linalg.norm(q)


class TeamGraph:
    """sigmas of the odometry between two keyframes d metres apart: rot[0] + rot[1] * d [rad], trans[0] + trans[1] * d [m];
    yaw_walk [rad / sqrt(m)] and trans_walk [m / sqrt(m)] for an odometry that drifts more."""

    def __init__(self, first, rot=(5.2e-4, 1e-4), trans=(0.005, 0.002), yaw_walk=0.0, trans_walk=0.0, loop_rot=0.0087,
                 loop_trans=0.1, min_loops=3):
        self.first, self.min_loops = first, min_loops
        self.rot, self.trans, self.yaw_walk, self.trans_walk = rot, trans, yaw_walk, trans_walk
        self.loop_sigma = [loop_rot] * 3 + [loop_trans] * 3
        self.odom, self.loops = {}, {}   # robot -> {index: T}; (robot, other) -> [(own, other, Z)]

    def add_keyframe(self, robot, k, T):
        self.odom.setdefault(robot, {})[k] = T

    def set_loops(self, robot, other, loops):
        self.loops[robot, other] = loops

    def start(self):
        """Odometry frame -> team frame per connected robot: the loop most other loops of the pair agree with."""
        T = {self.first: np.eye(4)} if self.first in self.odom else {}
        while True:
            best = None
            for (a, b), loops in self.loops.items():
                if (a in T) == (b in T):
                    continue
                new, old = (a, b) if b in T else (b, a)
                e = [(o, p, Z) for o, p, Z in loops if o in self.odom.get(a, {}) and p in self.odom.get(b, {})]
                if len(e) >= self.min_loops and (best is None or len(e) > len(best[2])):
                    best = new, old, e, a
            if best is None:
                return T
            new, old, e, a = best
            # frame of `new` in the frame of `old`, one guess per loop
            G = np.array([self.odom[old][p if new == a else o] @ (inv(Z) if new == a else Z) @ inv(self.odom[new][o if new == a else p])
                          for o, p, Z in e])
            c = np.array([self.odom[new][o if new == a else p][:3, 3] for o, p, _ in e]).mean(0)
            at = G[:, :3, :3] @ c + G[:, :3, 3]
            sample = np.linspace(0, len(e) - 1, min(len(e), 60)).astype(int)
            score = [np.median(np.linalg.norm(at - at[i], axis=1) +
                               5 * np.linalg.norm(log3(np.swapaxes(G[:, :3, :3], 1, 2) @ G[i, :3, :3]), axis=1)) for i in sample]
            T[new] = T[old] @ G[sample[int(np.argmin(score))]]

    def solve(self):
        """-> {robot: {index: T in the team frame}}, information (for covariance), index of (robot, k); None without a second robot"""
        T = self.start()
        if len(T) < 2:
            return None
        ids = [(r, k) for r in sorted(T) for k in sorted(self.odom[r])]
        at = {i: n for n, i in enumerate(ids)}
        I, J, Z, S, robust = [], [], [], [], []
        for a, b in zip(ids, ids[1:]):
            if a[0] != b[0]:
                continue
            z = inv(self.odom[a[0]][a[1]]) @ self.odom[b[0]][b[1]]
            d = np.linalg.norm(z[:3, 3])
            sr, st = self.rot[0] + self.rot[1] * d, self.trans[0] + self.trans[1] * d
            I.append(at[a]), J.append(at[b]), Z.append(z), robust.append(False)
            S.append([sr, sr, np.hypot(sr, self.yaw_walk * np.sqrt(d))] + [np.hypot(st, self.trans_walk * np.sqrt(d))] * 2 + [st])
        for (a, b), loops in self.loops.items():
            for o, p, z in loops:
                if (a, o) in at and (b, p) in at:
                    I.append(at[a, o]), J.append(at[b, p]), Z.append(z), S.append(self.loop_sigma), robust.append(True)
        X0 = np.array([T[r] @ self.odom[r][k] for r, k in ids])
        X, info, _ = optimise(X0, np.array(I), np.array(J), np.array(Z), np.array(S), np.array(robust),
                              at[self.first, min(self.odom[self.first])])
        # keep the first robot's own frame: its first keyframe stays where its odometry put it
        out = {}
        for (r, k), x in zip(ids, X):
            out.setdefault(r, {})[k] = x
        return out, info, at

    def result(self):
        s = self.solve()
        if s is None:
            return None
        X, info, at = s
        robots = {}
        for r, poses in X.items():
            k = max(poses)
            C = poses[k] @ inv(self.odom[r][k])
            v = np.sqrt(np.maximum(np.diag(covariance(info, at[r, k])), 0))
            robots[r] = dict(correction=[*C[:3, 3], *quaternion(C[:3, :3])], sigma=[v[3], v[4], v[2]],
                             track=[[int(i), *poses[i][:3, 3]] for i in sorted(poses)],
                             corrections=[[int(i), *D[:3, 3], *quaternion(D[:3, :3])]
                                          for i in sorted(poses) for D in [poses[i] @ inv(self.odom[r][i])]])
        return dict(frame=self.first, robots=robots)


def rounded(o):
    if isinstance(o, dict):
        return {k: rounded(v) for k, v in o.items()}
    if isinstance(o, (list, tuple)):
        return [rounded(v) for v in o]
    return round(float(o), 5) if isinstance(o, (float, np.floating)) else o


def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from skid_slam.msg import CloudInfo
    from std_msgs.msg import String

    class TeamGraphNode(Node):
        def __init__(self):
            super().__init__('team_graph')
            gp = lambda n, d: self.declare_parameter(n, d).value
            robots = [r for r in gp('robots', 'robot0,robot1,robot2').split(',') if r]
            self.save, context = gp('save', ''), gp('context_topic', 'context')
            self.graph = TeamGraph(robots[0], yaw_walk=gp('yaw_walk', 0.0), trans_walk=gp('trans_walk', 0.0),
                                   loop_rot=gp('loop_rot', 0.0087), loop_trans=gp('loop_trans', 0.1))
            self.changed = False
            latched = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.pub = self.create_publisher(String, 'team_graph', latched)
            for r in robots:
                self.create_subscription(CloudInfo, f'/{r}/{gp(f"keyframe_topic_{r}", "skid_slam/mapping/cloud_info")}',
                                         lambda m, r=r: self.on_keyframe(r, m), 20)
                self.create_subscription(String, f'/{r}/{context}/held_loops', self.on_loops, latched)
            self.create_timer(gp('period', 2.0), self.step)

        def on_keyframe(self, r, m):
            self.graph.add_keyframe(r, int(m.imu_available), matrix(m.initial_guess_x, m.initial_guess_y, m.initial_guess_z,
                                                                    m.initial_guess_roll, m.initial_guess_pitch, m.initial_guess_yaw))
            self.changed = True

        def on_loops(self, m):
            d = json.loads(m.data)
            self.graph.set_loops(d['robot'], d['other'], [(l[0], l[1], matrix(*l[2:8])) for l in d['loops']])
            self.changed = True

        def step(self):
            if not self.changed:
                return
            self.changed = False
            t = self.get_clock().now().nanoseconds * 1e-9
            r = self.graph.result()
            if r is None:
                return
            text = json.dumps(rounded(dict(stamp=t, loops={f'{a}-{b}': len(l) for (a, b), l in self.graph.loops.items()}, **r)))
            self.pub.publish(String(data=text))
            if self.save:
                with open(self.save, 'a') as f:
                    f.write(text + '\n')

    rclpy.init()
    rclpy.spin(TeamGraphNode())


if __name__ == '__main__':
    main()
