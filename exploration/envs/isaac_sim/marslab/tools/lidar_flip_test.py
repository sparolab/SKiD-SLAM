#!/usr/bin/env python3
"""Counts lidar scans in which part of the points is turned by 180 deg about the lidar axis, on MarsLab's publisher and
on the raw renderer output at the same time:
  LIDAR_SOURCE=both scripts/run.sh, then in the jazzy container: python3 tools/lidar_flip_test.py OUT_PREFIX [SCANS] [TERRAIN.npz]
It drives the rover round a 2 m circle next to its start, steered by ground truth, stops 5 s in every 25 s, and checks every scan of lidar/points (raw) and
lidar/points_buffer (MarsLab's) in two independent ways:
  body     returns off the rover's own body: at least 50 returns where the body is only after a turn of 180 deg (the
           body's shape is learned from the first 90 scans of each topic, standing)
  terrain  returns 4-12 m away, placed with the ground-truth pose, against the scene's terrain heights: at least 15 %
           more than 0.3 m off, and most of these fit after a turn of 180 deg (needs TERRAIN.npz)
A rock within 2.6 m of the lidar can look like a turned body, so a run counts only if the lidar stayed 4 m from every rock
(printed; needs TERRAIN.npz).
Prints the counts with 95 % intervals; OUT_PREFIX.npz keeps every flagged scan, OUT_PREFIX.csv one line per scan."""
import math
import sys
import time

import numpy as np

LIDAR = np.array([0.45, 0.25, 2.2])      # in Body_Chassis
CELL, N, LOW = 0.1, 64, np.array([-3.2, -3.2, 0.0])
TURN = np.array([-1.0, -1.0, 1.0])       # 180 deg about the lidar axis


def cells(p):
    k = np.floor((p + LIDAR - LOW) / CELL).astype(int)
    return k, ((k >= 0) & (k < N)).all(1)


class Body:
    """The rover's own shape as the lidar sees it."""

    def __init__(self, learn=90):
        self.hits, self.left, self.grid = np.zeros((N, N, N), np.int32), learn, None

    def near(self, a):
        r = np.linalg.norm(a, axis=1)
        return a[(r < 2.6) & (a[:, 2] > 0.35 - LIDAR[2])]      # above the ground

    def learn(self, a):
        k, ok = cells(self.near(a))
        self.hits[tuple(np.unique(k[ok], axis=0).T)] += 1
        self.left -= 1
        if self.left == 0:
            g = self.hits >= 3
            for axis in range(3):                              # one cell of tolerance
                g = g | np.roll(g, 1, axis) | np.roll(g, -1, axis)
            self.grid = g

    def inside(self, a):
        k, ok = cells(a)
        out = np.zeros(len(a), bool)
        out[ok] = self.grid[tuple(k[ok].T)]
        return out

    def flipped(self, a):
        a = self.near(a)
        return int((~self.inside(a) & self.inside(a * TURN)).sum())


class Terrain:
    def __init__(self, path):
        d = np.load(path)
        self.T, self.o, self.r, self.rocks = d['T'], np.array([d['x0'], d['y0']]), float(d['res']), d['rocks']

    def off(self, a, R, t):
        """|height error| of lidar points a, NaN outside the grid or within 1 m of a rock."""
        w = (a + LIDAR) @ R.T + t
        k = np.floor((w[:, :2] - self.o) / self.r).astype(int)
        ok = (k >= 0).all(1) & (k[:, 0] < self.T.shape[1]) & (k[:, 1] < self.T.shape[0])
        for b in self.rocks:
            ok &= ~((w[:, 0] > b[0] - 1) & (w[:, 0] < b[3] + 1) & (w[:, 1] > b[1] - 1) & (w[:, 1] < b[4] + 1))
        out = np.full(len(a), np.nan)
        out[ok] = np.abs(w[ok, 2] - self.T[k[ok, 1], k[ok, 0]])
        return out

    def rock_distance(self, R, t):
        x, y = (R @ LIDAR + t)[:2]
        b = self.rocks
        return float(np.hypot(np.maximum.reduce([b[:, 0] - x, 0 * b[:, 0], x - b[:, 3]]),
                              np.maximum.reduce([b[:, 1] - y, 0 * b[:, 0], y - b[:, 4]])).min())

    def flipped(self, a, R, t):
        """(share of returns off the terrain, share of those that fit after a turn of 180 deg)"""
        r = np.linalg.norm(a, axis=1)
        a = a[(r > 4) & (r < 12)][::4]
        e = self.off(a, R, t)
        bad = e > 0.3
        n = np.isfinite(e).sum()
        if n < 200:                        # too few to judge
            return -1.0, 0.0
        if not bad.any():
            return 0.0, 0.0
        f = self.off(a[bad] * TURN, R, t)
        return bad.sum() / n, float(np.mean(f[np.isfinite(f)] < 0.3)) if np.isfinite(f).any() else 0.0


def interval(k, n):
    """Exact 95 % interval of k of n (bisection on the binomial tail)."""
    def tail(p, m):                    # P(X <= m)
        if p <= 0 or p >= 1:
            return float(p <= 0)
        logs = [math.lgamma(n + 1) - math.lgamma(i + 1) - math.lgamma(n - i + 1) + i * math.log(p) + (n - i) * math.log1p(-p)
                for i in range(m + 1)]
        return min(1.0, sum(map(math.exp, logs)))

    def solve(f):
        lo, hi = 0.0, 1.0
        for _ in range(60):
            mid = (lo + hi) / 2
            lo, hi = (mid, hi) if f(mid) else (lo, mid)
        return lo
    return (0.0 if k == 0 else solve(lambda p: 1 - tail(p, k - 1) < 0.025)), solve(lambda p: tail(p, k) > 0.025)


def main():
    import rclpy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from rclpy.utilities import remove_ros_args
    from sensor_msgs.msg import PointCloud2

    argv = remove_ros_args(sys.argv)
    out, want = argv[1], int(argv[2]) if len(argv) > 2 else 12000
    terrain = Terrain(argv[3]) if len(argv) > 3 else None
    rclpy.init()
    n = rclpy.create_node('lidar_flip_test', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
    S = {k: {'body': Body(), 'rows': [], 'keep': [], 'last': None} for k in ('raw', 'buffer')}
    G = {'pose': None, 't': 0.0, 't0': None, 'start': None, 'rock': math.inf, 'away': 0.0}

    def on_gt(m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        x, y, z, w = q.x, q.y, q.z, q.w
        G['pose'] = (np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                               [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                               [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]), np.array([p.x, p.y, p.z]))
        G['t'] = m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec
        if G['t0'] is None:
            G['t0'], G['start'] = G['t'], G['pose']
        G['away'] = max(G['away'], float(np.linalg.norm((G['pose'][1] - G['start'][1])[:2])))
        if terrain:
            G['rock'] = min(G['rock'], terrain.rock_distance(*G['pose']))

    def on_scan(name, m):
        s, t = S[name], m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec
        if G['pose'] is None:
            return
        a = np.frombuffer(bytes(m.data), np.float32).reshape(-1, m.point_step // 4)[:, :3]
        if s['body'].grid is None:
            s['body'].learn(a)
            return
        b = s['body'].flipped(a)
        f = terrain.flipped(a, *G['pose']) if terrain else (-1.0, 0.0)
        flag = (b >= 50) + 2 * (f[0] >= 0.15 and f[1] > 0.5)
        s['rows'].append((t, len(a), b, *f, flag))
        if flag:
            s['keep'].append((t, flag, a, s['last'], G['pose']))
            print(f'{name}: scan at {t:.3f} s flagged: body returns {b}, off terrain {f[0]:.2f} (fit when turned {f[1]:.2f})', flush=True)
        else:
            s['last'] = a

    qos = QoSProfile(depth=60, reliability=ReliabilityPolicy.BEST_EFFORT)
    n.create_subscription(Odometry, '/rover/GT_Trajectory', on_gt, qos)
    n.create_subscription(PointCloud2, '/rover/lidar/points', lambda m: on_scan('raw', m), qos)
    n.create_subscription(PointCloud2, '/rover/lidar/points_buffer', lambda m: on_scan('buffer', m), qos)
    cmd, sent, wall = n.create_publisher(Twist, '/rover/cmd_vel', 10), -1.0, time.time()

    def drive():
        """6 s standing (the body's shape), then 20 s driving and 5 s standing in turns, on a circle left of the start."""
        u = G['t'] - G['t0'] - 6.0
        if u < 0 or u % 25.0 > 20.0 or G['away'] > 6.0:
            return 0.0, 0.0
        yaw = lambda R: math.atan2(R[1, 0], R[0, 0])
        R0, t0 = G['start']
        d = (G['pose'][1] - t0)[:2] - 2.0 * np.array([-math.sin(yaw(R0)), math.cos(yaw(R0))])
        want = math.atan2(d[1], d[0]) + math.pi / 2 + math.atan(np.hypot(*d) - 2.0)
        err = (want - yaw(G['pose'][0]) + math.pi) % (2 * math.pi) - math.pi
        return 0.3, min(max(0.15 + err, -0.25), 0.25)
    while rclpy.ok() and len(S['raw']['rows']) < want:
        rclpy.spin_once(n, timeout_sec=0.2)
        if G['t0'] is not None and G['t'] - sent > 0.05:
            c = Twist()
            c.linear.x, c.angular.z = map(float, drive())
            cmd.publish(c)
            sent = G['t']
        if time.time() - wall > 60:
            wall = time.time()
            print(f'sim {G["t"]:.0f} s: ' + ', '.join(f'{k} {len(s["rows"])} scans {sum(r[5] > 0 for r in s["rows"])} flagged'
                                                    for k, s in S.items()), flush=True)
    cmd.publish(Twist())
    save = {}
    for k, s in S.items():
        R = np.array(s['rows']).reshape(-1, 6)
        c = [int((R[:, 5].astype(int) & b > 0).sum()) for b in (1, 2, 3)]
        lo, hi = interval(c[2], max(len(R), 1))
        rate = (len(R) - 1) / (R[-1, 0] - R[0, 0]) if len(R) > 1 else 0.0
        print(f'SUMMARY {k}: {len(R)} scans ({rate:.2f} Hz, median {np.median(R[:, 1]) if len(R) else 0:.0f} points, 5th percentile {np.percentile(R[:, 1], 5) if len(R) else 0:.0f}), flips {c[2]} '
              f'(body {c[0]}, terrain {c[1]}, {int((R[:, 3] < 0).sum())} scans with too few returns for the terrain check) = {100 * c[2] / max(len(R), 1):.3f} % (95 % {100 * lo:.3f}-{100 * hi:.3f})')
        np.savetxt(f'{out}_{k}.csv', R, delimiter=',', header='t,points,body_returns_turned,off_terrain,fit_when_turned,flag', fmt='%.4f')
        for i, (t, flag, a, last, pose) in enumerate(s['keep']):
            save[f'{k}_{i}_t'], save[f'{k}_{i}'], save[f'{k}_{i}_before'] = t, a, last if last is not None else a[:0]
            save[f'{k}_{i}_R'], save[f'{k}_{i}_xyz'] = pose
    print(f'lidar at least {G["rock"]:.1f} m from every rock, rover at most {G["away"]:.1f} m from its start')
    B, W = (np.array([r[0] for r in S[k]['rows'] if r[5]]) for k in ('buffer', 'raw'))
    print(f'buffer flips with a raw flip within 0.05 s: {sum(len(W) > 0 and np.abs(W - t).min() < 0.05 for t in B)} of {len(B)}')
    np.savez_compressed(f'{out}.npz', **save)


if __name__ == '__main__':
    main()
