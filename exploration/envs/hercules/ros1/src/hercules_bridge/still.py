"""When have all robots come to rest after the simulator set them down? Uses true poses; only the start of the sensor topics depends on it."""
from collections import deque

import numpy as np

FIRST_NS = 6000000000        # not before this stamp: the Go2 settles until about 5 s
WINDOW = 200                 # samples of 5 ms = 1 s
MOVE_M = 0.002               # largest spread of each position axis in the window
SPEED = 0.01                 # m/s, largest speed in the window
RATE = 0.01                  # rad/s, largest turn rate in the window


class StillCheck:
    def __init__(self, robots):
        self.rows = [deque(maxlen=WINDOW) for _ in range(robots)]

    def add(self, stamp_ns, poses):
        """poses: one (position, quaternion, velocity, rate) per robot; True once every robot is still"""
        for row, (p, _, v, w) in zip(self.rows, poses):
            row.append(np.r_[p, np.linalg.norm(v), np.linalg.norm(w)])
        if stamp_ns < FIRST_NS or len(self.rows[0]) < WINDOW:
            return False
        for row in self.rows:
            a = np.array(row)
            if np.ptp(a[:, :3], axis=0).max() > MOVE_M or a[:, 3].max() > SPEED or a[:, 4].max() > RATE:
                return False
        return True
