"""The or-tools program of this package (minmax_vrp) as a function: one process kept open, a problem per call."""
import math
import subprocess

# The time the routing search gets per problem. Ours: the server plans once a second. Public M-TARE gives its own
# routing 80 ms inside a robot's planning cycle; against the exact routes of 60 small problems (2-3 robots, up to 7
# cells) this program was longer in 2-3 at 80 ms, in 1 at 300 ms, in none at 1000 ms (test/test_minmax_vrp.py).
LIMIT_MS = 500


class MinMaxVrp:
    def __init__(self, program, limit_ms=LIMIT_MS):
        self.program, self.limit_ms, self.process = program, int(limit_ms), None
        self.failures = 0

    def _open(self):
        if self.process is None or self.process.poll() is not None:
            # its standard error holds one line per problem ("... without sane timeout": the limit is given as a
            # search monitor, which that check does not see) and is not kept
            self.process = subprocess.Popen([self.program], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                            stderr=subprocess.DEVNULL, text=True, bufsize=1)

    def solve(self, matrix, n_starts, forbidden=()):
        """Routes [[node number]] per start over the matrix (metres, math.inf = no way), or None (no routes without a
        missing way, or the program did not answer). forbidden: [(start, node)]: that node is on no route of that
        start."""
        n = len(matrix)
        if n == n_starts:
            return [[] for _ in range(n_starts)]
        rows = [' '.join('-1' if math.isinf(v) else '%.2f' % v for v in row) for row in matrix]
        try:
            self._open()
            pairs = ''.join('%d %d\n' % pair for pair in forbidden)
            self.process.stdin.write('%d %d %d %d\n%s\n%s' % (n_starts, n, self.limit_ms, len(forbidden), '\n'.join(rows), pairs))
            self.process.stdin.flush()
            first = self.process.stdout.readline().strip()
            if first != 'OK':
                self.failures += first != 'NONE'
                return None
            return [[int(w) for w in self.process.stdout.readline().split()[1:]] for _ in range(n_starts)]
        except (OSError, ValueError):
            self.failures += 1
            self.process = None
            return None

    def close(self):
        if self.process is not None and self.process.poll() is None:
            self.process.stdin.close()
            self.process.wait(timeout=5)
