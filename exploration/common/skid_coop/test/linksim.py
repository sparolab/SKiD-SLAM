"""Robots with skid_coop.coop_parts over a link that is up and down, without ROS. The link is LinkModel's: per directed link in the
order sent, a message waits while the link is down and is dropped after 30 s."""
import os
import sys
from collections import deque

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'python'))
from skid_coop import coop_parts as P  # noqa: E402

HOLD_S = 30.0
ROS_BYTES = 12   # UInt8MultiArray around the data


class Net(object):
    """robots: names; up(a, b, t) -> bool. handed[(receiver, sender)] = [(t, Announcement)] in the order handed on"""

    def __init__(self, robots, up=lambda a, b, t: True, step=0.25, epochs=None):
        self.robots, self.up, self.step = list(robots), up, step
        self.p = {r: P.Parts(r, robots, (epochs or {}).get(r, 100 + i)) for i, r in enumerate(robots)}
        self.queue = {(a, b): deque() for a in robots for b in robots if a != b}
        self.handed = {(a, b): [] for a in robots for b in robots if a != b}
        self.log = []          # (t, from, to, kind, bytes, delivered)
        self.t, self.dead = 0.0, set()
        self.lose = lambda t, a, b, kind, data: False

    def send(self, a, messages):
        for to, kind, data in messages:
            for b in ([m for m in self.robots if m != a] if to is None else [to]):
                self.queue[a, b].append((self.t, kind, data))

    def announce(self, robot, stream, data, stamp=None, frame='map'):
        self.send(robot, self.p[robot].announce(stream, self.t if stamp is None else stamp, frame, data, self.t))

    def deliver(self):
        for (a, b), q in self.queue.items():
            while q:
                t, kind, data = q[0]
                if self.t - t > HOLD_S:
                    q.popleft()
                    self.log.append((t, a, b, kind, len(data) + ROS_BYTES, False))
                    continue
                if not self.up(a, b, self.t):
                    break
                q.popleft()
                lost = b in self.dead or self.lose(self.t, a, b, kind, data)
                self.log.append((t, a, b, kind, len(data) + ROS_BYTES, not lost))
                if lost:
                    continue
                messages, handed = self.p[b].receive(a, data, self.t)
                self.send(b, messages)
                self.handed[b, a] += [(self.t, x) for _, x in handed]

    def run(self, until, each=None):
        while self.t < until - 1e-9:
            if each:
                each(self.t)
            self.deliver()
            for r in self.robots:
                if r not in self.dead:
                    self.send(r, self.p[r].tick(self.t))
            self.deliver()
            self.t = round(self.t + self.step, 6)

    def missing(self, receiver, sender):
        r, own = self.p[receiver].mates[sender], self.p[sender].own
        return sum(1 for s in P.STREAMS for n in range(1, len(own.store[s]) + 1) if not r.s[s].has(n) or r.epoch != own.epoch)

    def cells(self, receiver, sender, stream=P.MAP):
        """the last value of every cell as handed on"""
        out = {}
        for _, a in self.handed[receiver, sender]:
            if a.stream != stream:
                continue
            if stream == P.MAP:
                out.update(zip(P.map_keys(a.data).tolist(), a.data[:, 3].tolist()))
            else:
                _, tiles = P.terrain_tiles(a.data)
                raw = np.frombuffer(b''.join(t[3] for t in tiles), P._CELL)
                out.update(zip(P.terrain_keys(tiles).tolist(), raw['ground'].tolist()))
        return out

    def truth(self, sender, stream=P.MAP):
        out = {}
        for a in self.p[sender].own.store[stream]:
            if stream == P.MAP:
                out.update(zip(P.map_keys(a.data).tolist(), a.data[:, 3].tolist()))
            else:
                _, tiles = P.terrain_tiles(a.data)
                raw = np.frombuffer(b''.join(t[3] for t in tiles), P._CELL)
                out.update(zip(P.terrain_keys(tiles).tolist(), raw['ground'].tolist()))
        return out

    def bytes(self, kind=None, delivered=None, pair=None):
        return sum(e[4] for e in self.log if (kind is None or e[3] == kind) and (delivered is None or e[5] == delivered)
                   and (pair is None or e[1:3] == pair))


def cells(n, start=0, value=1.0, y=0):
    c = np.zeros((n, 4), np.float32)
    c[:, 0] = (np.arange(start, start + n) % 1000) * 0.8 + 0.4
    c[:, 1] = (np.arange(start, start + n) // 1000) * 0.8 + 0.4 + y
    c[:, 3] = value
    return c


def terrain(places, ground, sender='robot1', stamp=0.0):
    """encodeTerrain in Python: places [(x, y)] of 0.4 m cells, one ground value (cm) for all"""
    import struct
    tiles = {}
    for x, y in places:
        tiles.setdefault((x // 16, y // 16), []).append((x % 16) * 16 + y % 16)
    out = []
    for k in sorted(tiles):
        bits = np.zeros(256, np.uint8)
        bits[tiles[k]] = 1
        cell = np.zeros(int(bits.sum()), P._CELL)
        cell['ground'] = ground
        out.append((k[0], k[1], np.packbits(bits, bitorder='little').tobytes(), cell.tobytes()))
    head = struct.pack('<IB', P._TERRAIN_MAGIC, len(sender)) + sender.encode() + struct.pack('<d', stamp)
    return P.terrain_bytes(head, out)
