"""Test worker: a keyframe record's payload is the JSON lines the worker answers with. No registration."""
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
    if kind == b"K":
        print(body[9:].decode(), flush=True)      # after the robot index (uint8) and the stamp (float64)
    elif kind == b"P":
        print('{"event":"pong"}', flush=True)
