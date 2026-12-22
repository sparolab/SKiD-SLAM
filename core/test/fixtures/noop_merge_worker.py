"""Transport-test worker: drain records and answer barriers; never perform registration.

Tests exercise the real RobotMerge and MapFusion, isolating only Commerge++'s
external registration process. This is NOT a SLAM-quality test.
"""
import struct
import sys

while True:
    header = sys.stdin.buffer.read(5)
    if not header:
        break
    kind, size = struct.unpack("<cI", header)
    body = sys.stdin.buffer.read(size)
    if len(body) != size:
        raise RuntimeError("truncated test record")
    if kind == b"P":
        print('{"event":"pong"}', flush=True)
