#!/usr/bin/env python3
"""A small stand-in for the HERCULES simulator, for tests of the ROS side without Unreal, MuJoCo or a GPU. NOT a physics simulation: the
robots follow their commands exactly (with an acceleration limit), pass through everything, and the IMU has no noise. Same calls, axes,
stamps and buffers as the interface the bridge uses; LiDAR rays are cast against the boxes and the ground of the map file. The other robots
are not visible in the scans.

  stand_in_simulator.py --map maps/wiring.json --port 41461 --rtf 0.2 --drone-channels 70 [--noise-preset presets/noise_accbias0.json] [--seed 1] [--scripted]
--noise-preset: the LiDARs' range noise of the file (range_noise_m), as the simulator adds it with the same option; the file's IMU noise is left out.
  Without it every scan of a standing robot is the same, and what a map built by voxblox's fast integrator leaves open then stays open: it casts
  a ray only up to a voxel that another ray of the scan has seen. A planner can stand at its start here for that reason alone.
--scripted: the robots ignore commands; the drone climbs and flies a fixed path, so that two runs give identical samples."""
import argparse
import collections
import json
import math
import os
import socketserver
import sys
import threading
import time

import msgpack
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'src'))
from hercules_bridge.clouds import Pattern  # noqa: E402
from hercules_bridge.frames import flip, flip_quat, rotate  # noqa: E402

STEP = 5000000
SPACING = 59.0 / 39                                  # deg between two rings of the Go2's and the drone's LiDAR
#            name      start   body height  IMU in the body            LiDAR z  channels, columns, lowest, highest ring
ROBOTS = {'Husky1': ('robot1', 0.124, (0.19, 0.0, 0.149), 0.45, (64, 1024, -22.5, 22.5)),
          'Go2': ('robot2', 0.317, (-0.02557, 0.0, 0.04232), 0.15, (40, 512, -7.0, 52.0)),
          'Drone1': ('robot3', 0.193, (0.0, 0.0, 0.0), 0.15, (40, 512, -7.0, 52.0))}

PRESET_NAME = {'Husky1': 'husky', 'Go2': 'go2', 'Drone1': 'drone'}


class World:
    def __init__(self, boxes):
        self.centre = np.array([b['center'] for b in boxes], 'f4')
        self.half = np.array([b['size'] for b in boxes], 'f4') / 2
        a = np.radians([b['yaw_deg'] for b in boxes])
        self.cos, self.sin = np.cos(a).astype('f4'), np.sin(a).astype('f4')

    def cast(self, origin, rays, limit):
        """distance along each unit ray to the first box or the ground plane; inf for none"""
        with np.errstate(divide='ignore', invalid='ignore'):
            best = np.where(rays[:, 2] < 0, -origin[2] / rays[:, 2], np.inf).astype('f4')
            for i in range(len(self.centre)):
                o = (origin - self.centre[i]).astype('f4')
                if math.hypot(o[0], o[1]) - math.hypot(*self.half[i][:2]) > limit:
                    continue
                c, s = self.cos[i], self.sin[i]
                o = np.array([c * o[0] + s * o[1], -s * o[0] + c * o[1], o[2]], 'f4')
                near, far = np.zeros(len(rays), 'f4'), best.copy()
                for k, d in enumerate((c * rays[:, 0] + s * rays[:, 1], -s * rays[:, 0] + c * rays[:, 1], rays[:, 2])):
                    a, b = (-self.half[i][k] - o[k]) / d, (self.half[i][k] - o[k]) / d
                    near, far = np.fmax(near, np.fmin(a, b)), np.fmin(far, np.fmax(a, b))
                best = np.where((near <= far) & (near > 0), near, best)
        best[best > limit] = np.inf
        return best


class Robot:
    def __init__(self, vehicle, start, height, imu, lidar_z, lidar):
        self.vehicle, self.imu, self.lidar_z, self.air = vehicle, np.array(imu), lidar_z, vehicle == 'Drone1'
        self.p, self.yaw = np.array([start[0], start[1], height], float), math.radians(start[2])
        self.v, self.w, self.command, self.stamp = np.zeros(3), 0.0, np.zeros(4), -10 ** 18      # v in heading axes
        self.pattern = Pattern(*lidar, 60.0)
        self.info = dict(channels=lidar[0], columns=lidar[1], elev_min_deg=lidar[2], elev_max_deg=lidar[3], range_m=60.0, rate_hz=10.0)
        self.samples = {'imu': collections.deque(maxlen=12000), 'pose': collections.deque(maxlen=12000), 'scan': collections.deque(maxlen=300)}
        self.seq = dict(imu=0, pose=0, scan=0)

    def quat(self):
        return np.array([math.cos(self.yaw / 2), 0.0, 0.0, math.sin(self.yaw / 2)])

    def step(self, t, dt, wanted):
        dv, dw = wanted[:3] - self.v, wanted[3] - self.w
        n = np.linalg.norm(dv)
        dv = dv * min(1.0, 1.0 * dt / n) if n > 0 else dv
        dw = max(-2.0 * dt, min(2.0 * dt, dw))
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        before = np.array([c * self.v[0] - s * self.v[1], s * self.v[0] + c * self.v[1], self.v[2]])
        self.v, self.w = self.v + dv, self.w + dw
        self.yaw = math.remainder(self.yaw + self.w * dt, 2 * math.pi)
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        after = np.array([c * self.v[0] - s * self.v[1], s * self.v[0] + c * self.v[1], self.v[2]])
        self.p = self.p + after * dt
        w, r = np.array([0.0, 0.0, self.w]), self.imu
        acc = (after - before) / dt + np.array([0.0, 0.0, 9.81])
        f = rotate(self.quat() * [1, -1, -1, -1], acc) + np.cross([0, 0, dw / dt], r) + np.cross(w, np.cross(w, r))
        self.add('imu', t, np.r_[flip(w), flip(f)])
        self.add('pose', t, np.r_[flip(self.p), flip_quat(self.quat()), flip(after), flip(w)])

    def add(self, kind, t, data):
        self.samples[kind].append((self.seq[kind], t, data))
        self.seq[kind] += 1


class Simulator:
    def __init__(self, a):
        m = json.load(open(a.map))
        self.world, self.lock, self.now, self.rtf, self.scripted = World(m['boxes']), threading.Lock(), 10 ** 9, a.rtf, a.scripted
        noise = json.load(open(a.noise_preset))['robots'] if a.noise_preset else {}
        self.noise = {v: noise[k]['lidar']['range_noise_m'] for v, k in PRESET_NAME.items()} if noise else {}
        self.random = np.random.default_rng(a.seed)
        self.robots = {}
        for v, (r, h, imu, z, lidar) in ROBOTS.items():
            if v == 'Drone1' and a.drone_channels > 40:
                extra = a.drone_channels - 40
                lidar = (a.drone_channels, 512, -7.0 - extra * SPACING, 52.0)
            self.robots[v] = Robot(v, next(s for k, s in m['starts'].items() if k.startswith(r)), h, imu, z, lidar)
        threading.Thread(target=self.loop, daemon=True).start()

    def wanted(self, r, t):
        if self.scripted:
            s = (t - 14 * 10 ** 9) * 1e-9
            if not r.air or s < 0:
                return np.zeros(4)
            return np.array([0, 0, 0.45, 0]) if s < 4 else np.array([0.5 * math.sin(s / 3) ** 2, 0.1, 0.05 * math.sin(s), 0.2 * math.sin(s / 2)])
        if t - r.stamp > 5 * 10 ** 8:
            return np.zeros(4)
        return r.command if r.air else np.array([r.command[0], r.command[1] if r.vehicle == 'Go2' else 0.0, 0.0, r.command[3]])

    def loop(self):
        wall, start = time.time(), self.now
        while True:
            t = self.now + STEP
            with self.lock:
                for r in self.robots.values():
                    r.step(t, STEP * 1e-9, self.wanted(r, t))
            if t % 10 ** 8 == 0:
                for r in self.robots.values():
                    q, o = r.quat(), r.p + [0, 0, r.lidar_z]
                    rays = r.pattern.directions.reshape(-1, 3)
                    world = rays @ np.array([[math.cos(r.yaw), math.sin(r.yaw), 0], [-math.sin(r.yaw), math.cos(r.yaw), 0], [0, 0, 1]], 'f4')
                    d = self.world.cast(o, world, 60.0)
                    hit = np.flatnonzero(np.isfinite(d))
                    if self.noise:
                        d = (d + self.random.normal(0.0, self.noise[r.vehicle], len(d))).astype('f4')
                    xyz = flip(rays[hit] * d[hit][:, None]).astype('<f4')
                    with self.lock:
                        r.add('scan', t, dict(t=t, n=len(hit), pose=[float(x) for x in np.r_[flip(r.p), flip_quat(q)]], xyz=xyz.tobytes(),
                                              channel=(hit % r.pattern.channels).astype('<u2').tobytes(), column=(hit // r.pattern.channels).astype('<u2').tobytes()))
            self.now = t
            ahead = (t - start) * 1e-9 / self.rtf - (time.time() - wall)
            if ahead > 0:
                time.sleep(ahead)

    def since(self, kind, vehicle, t):
        with self.lock:
            q, now = self.robots[vehicle].samples[kind], self.now
            rows = []
            for x in reversed(q):                       # the new ones are at the end
                if x[1] <= t:
                    break
                if x[1] <= now:
                    rows.append(x)
            rows.reverse()
        return now, (rows[0][0] if rows else 0), rows

    def call(self, name, a):
        if name == 'getLockstepTime':
            return self.now
        if name == 'getHerculesInfo':
            return json.dumps(dict(clock='stand-in', map='stand-in', imu_noise='none', vehicles={v: dict(lidar=r.info) for v, r in self.robots.items()}))
        if name == 'setCommand':
            with self.lock:
                r = self.robots[a[0]]
                r.command, r.stamp = np.array([a[1], -a[2], -a[3], -a[4]], float), self.now
            return self.now
        if name in ('getImuSince', 'getPoseSince'):
            now, first, rows = self.since({'getImuSince': 'imu', 'getPoseSince': 'pose'}[name], a[0], a[1])
            return dict(now=now, count=len(rows), dropped=0, first_seq=first, t=np.array([x[1] for x in rows], '<u8').tobytes(),
                        data=np.array([x[2] for x in rows], '<f8').tobytes())
        if name == 'getLidarSince':
            now, first, rows = self.since('scan', a[0], a[1])
            return dict(now=now, count=len(rows), dropped=0, first_seq=first, scans=[x[2] for x in rows])
        raise KeyError(name)


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--map', required=True); p.add_argument('--port', type=int, default=41461); p.add_argument('--rtf', type=float, default=0.2)
    p.add_argument('--drone-channels', type=int, default=70); p.add_argument('--scripted', action='store_true')
    p.add_argument('--noise-preset'); p.add_argument('--seed', type=int, default=1)
    simulator = Simulator(p.parse_args())

    class Handler(socketserver.BaseRequestHandler):
        def handle(self):
            u = msgpack.Unpacker(raw=False)
            while True:
                data = self.request.recv(1 << 16)
                if not data:
                    return
                u.feed(data)
                for m in u:
                    try:
                        self.request.sendall(msgpack.packb([1, m[1], None, simulator.call(m[2], m[3])], use_bin_type=True))
                    except (KeyError, IndexError) as e:
                        self.request.sendall(msgpack.packb([1, m[1], repr(e), None]))

    class Server(socketserver.ThreadingTCPServer):
        allow_reuse_address, daemon_threads = True, True
    with Server(('127.0.0.1', p.parse_args().port), Handler) as s:
        print('stand-in simulator ready', flush=True)
        s.serve_forever()


if __name__ == '__main__':
    main()
