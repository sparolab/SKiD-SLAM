#!/usr/bin/env python3
"""A stand-in for this environment's registration program in the node test (merge.test): the same pipes
(skid_kiss_register --dense: per cloud [u32 n][u32 n_far][n x 3 f32] in, [u8 accepted][20 f64] out), no registration.
The test's scans all hold the same LANDMARKS points in one order, so the first LANDMARKS points of the two clouds are
the same points in two frames: the transform is their rigid fit."""
import struct
import sys

import numpy as np

LANDMARKS = int(sys.argv[2]) if len(sys.argv) > 2 else 0


def cloud(stream):
    head = stream.read(8)
    if len(head) < 8:
        sys.exit(0)
    n, _far = struct.unpack('<II', head)
    return np.frombuffer(stream.read(12 * n), dtype='<f4').reshape(n, 3).astype(float)


def fit(target, source):
    ct, cs = target.mean(axis=0), source.mean(axis=0)
    U, _, Vt = np.linalg.svd((source - cs).T @ (target - ct))
    D = np.diag([1.0, 1.0, np.sign(np.linalg.det(Vt.T @ U.T))])
    T = np.eye(4)
    T[:3, :3] = Vt.T @ D @ U.T
    T[:3, 3] = ct - T[:3, :3] @ cs
    return T


assert sys.argv[1] == '--dense'
try:
    while True:
        target, source = cloud(sys.stdin.buffer), cloud(sys.stdin.buffer)
        ok = len(target) >= LANDMARKS and len(source) >= LANDMARKS
        T = fit(target[:LANDMARKS], source[:LANDMARKS]) if ok else np.eye(4)
        sys.stdout.buffer.write(struct.pack('<B20d', int(ok), 0.9, 0.01, 0.01, 0.0, *T.reshape(16)))
        sys.stdout.buffer.flush()
except KeyboardInterrupt:
    pass
