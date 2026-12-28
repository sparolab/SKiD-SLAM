"""The simulator's own poses at 200 Hz (truth.bin): stamp in ns, then for each robot x y z, qx qy qz qw, velocity, turn rate."""
import numpy as np

from records import Missing

COLUMNS = 40
BODY = {'hercules_husky': (.99, .67, .39), 'hercules_go2': (.70, .31, .40), 'drone': (.98, .98, .30)}   # the simulator's body boxes, m


def matrices(q):
    """quaternions x y z w -> n x 3 x 3"""
    x, y, z, w = (q / np.linalg.norm(q, axis=1, keepdims=True)).T
    return np.stack([np.stack([1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], -1),
                     np.stack([2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)], -1),
                     np.stack([2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)], -1)], 1)


class Truth:
    def __init__(self, run):
        data = np.fromfile(run.need('truth.bin'), '<f8')
        self.rows = data[:len(data) // COLUMNS * COLUMNS].reshape(-1, COLUMNS)
        if not len(self.rows):
            raise Missing('truth.bin')
        self.ns = self.rows[:, 0].astype('i8')
        self.t = self.rows[:, 0] * 1e-9
        # a file that was cut, at either end or in the middle, must not pass for the whole run; what it holds still counts. '' = nothing is missing
        cut = self.t[0] > run.gt[0]['t'] + 1 or self.t[-1] < run.end - 1 or np.diff(self.t).max(initial=0) > 1
        self.gap = 'truth.bin has gaps, it holds %.0f to %.0f s' % (self.t[0], self.t[-1]) if cut else ''

    def pose(self, r):
        k = 1 + 13 * (int(r[5:]) - 1)
        return self.rows[:, k:k + 7]

    def velocity(self, r):
        k = 8 + 13 * (int(r[5:]) - 1)
        return self.rows[:, k:k + 3]
