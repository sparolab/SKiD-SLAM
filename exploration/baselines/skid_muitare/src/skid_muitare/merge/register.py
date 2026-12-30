"""This environment's registration of two point clouds, as a process: skid_kiss_register --dense (KISS-Matcher, then
GICP both ways, with the environment's own checks; core/src/merge/kiss_register_main.cpp). The program is replaced
every RESTART calls, as the environment does (the matcher's library leaks memory per call)."""
import struct
import subprocess

import numpy as np

RESTART = 100


class Register:
    def __init__(self, program, more=()):
        self.program, self.more, self.process, self.calls, self.failures = program, list(more), None, 0, 0

    def close(self):
        if self.process is not None:
            try:
                self.process.stdin.close()
                self.process.wait(timeout=2)
            except Exception:
                self.process.kill()
                self.process.wait()
            self.process.stdout.close()
            self.process = None

    def __call__(self, target, target_far, source, source_far):
        """(accepted, T (4 x 4, target <- source) or None, {'share', 'error_forward', 'error_backward', 'closure_m'}).
        The clouds hold their points at least the environment's minimum range from their sensor first."""
        if self.process is None or self.process.poll() is not None or self.calls >= RESTART:
            self.close()
            self.process, self.calls = subprocess.Popen([self.program, '--dense'] + self.more, stdin=subprocess.PIPE, stdout=subprocess.PIPE), 0
        self.calls += 1
        try:
            for points, far in ((target, target_far), (source, source_far)):
                points = np.ascontiguousarray(points, dtype='<f4').reshape(-1, 3)
                self.process.stdin.write(struct.pack('<II', len(points), int(far)) + points.tobytes())
            self.process.stdin.flush()
            answer = self.process.stdout.read(1 + 8 * 20)
        except (BrokenPipeError, OSError):
            answer = b''
        if len(answer) != 161:
            self.failures += 1
            self.close()
            return False, None, {'error': 'the registration program gave no answer'}
        values = struct.unpack('<B20d', answer)
        info = {'share': values[1], 'error_forward': values[2], 'error_backward': values[3], 'closure_m': values[4]}
        return bool(values[0]), np.array(values[5:], dtype=float).reshape(4, 4), info
