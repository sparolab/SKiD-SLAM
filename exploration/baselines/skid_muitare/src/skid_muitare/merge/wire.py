"""The records of this environment's robot-to-robot link that the merge stage reads and writes
(core/src/merge/wire.cpp, version 1; little-endian as that code writes them on the machines it runs on).

    keyframe       'K'  robot, id, stamp, level, T_local_sensor (4 x 4, row-major), map frame, payload,
                        optional arrival level, optional place descriptor (R-SOLiD)
    scan request   'Q'  keyframe id
    scan response  'S'  keyframe id, available, points in the sensor frame

Every robot's merge node broadcasts its keyframes and answers scan requests in these records; the server of the
team reads the first, writes the second and reads the third. It writes no keyframe and no transform.
"""
import math
import struct

import numpy as np

VERSION = 1


class NotThisRecord(ValueError):
    pass


def _open(data, kind):
    data = bytes(data)
    if len(data) < 2 or data[0] != ord(kind) or data[1] != VERSION:
        raise NotThisRecord('not a %r record of version %d' % (kind, VERSION))
    return data


def _string(data, at):
    (n,) = struct.unpack_from('<H', data, at)
    at += 2
    if at + n > len(data):
        raise NotThisRecord('cut string')
    return data[at:at + n].decode('utf-8'), at + n


def keyframe(data):
    """{'robot', 'id', 'stamp', 'T' (4 x 4: map frame <- sensor), 'frame', 'descriptor' (float array, may be empty)}"""
    data = _open(data, 'K')
    try:
        robot, at = _string(data, 2)
        ident, stamp, _level = struct.unpack_from('<Qdd', data, at)
        at += 24
        T = np.array(struct.unpack_from('<16d', data, at), dtype=float).reshape(4, 4)
        at += 128
        frame, at = _string(data, at)
        (size,) = struct.unpack_from('<I', data, at)
        at += 4 + size
        descriptor = np.zeros(0, dtype=np.float32)
        if at + 8 <= len(data):                         # the optional arrival level (NaN: none)
            at += 8
            if at + 2 <= len(data):
                (n,) = struct.unpack_from('<H', data, at)
                at += 2
                descriptor = np.frombuffer(data, dtype='<f4', count=n, offset=at).copy()
                at += 4 * n
        if at > len(data):
            raise NotThisRecord('cut keyframe')
    except (struct.error, ValueError) as e:
        raise NotThisRecord(str(e))
    if not (np.all(np.isfinite(T)) and math.isfinite(stamp)):
        raise NotThisRecord('keyframe without a finite pose or time')
    return {'robot': robot, 'id': int(ident), 'stamp': float(stamp), 'T': T, 'frame': frame, 'descriptor': descriptor}


def scan_request(keyframe_id):
    return struct.pack('<BBQ', ord('Q'), VERSION, int(keyframe_id))


def scan_response(data):
    """(keyframe id, points (n x 3, sensor frame) or None when the robot no longer holds the scan)"""
    data = _open(data, 'S')
    try:
        ident, available, n = struct.unpack_from('<QBI', data, 2)
        if not available:
            return int(ident), None
        points = np.frombuffer(data, dtype='<f4', count=3 * n, offset=15).reshape(n, 3).astype(np.float64)
    except (struct.error, ValueError) as e:
        raise NotThisRecord(str(e))
    return int(ident), points


# For tests and stand-ins only: the two records the robots write, as wire.cpp writes them.
def encode_keyframe(robot, ident, stamp, T, descriptor, frame='map', level=-60.0, payload=b'', arrival=None):
    out = struct.pack('<BBH', ord('K'), VERSION, len(robot)) + robot.encode() + struct.pack('<Qdd', ident, stamp, level)
    out += struct.pack('<16d', *np.asarray(T, dtype=float).reshape(16)) + struct.pack('<H', len(frame)) + frame.encode()
    out += struct.pack('<I', len(payload)) + payload
    if arrival is not None or len(descriptor):
        out += struct.pack('<d', math.nan if arrival is None else arrival)
    if len(descriptor):
        out += struct.pack('<H', len(descriptor)) + np.asarray(descriptor, dtype='<f4').tobytes()
    return out


def encode_scan_response(ident, points):
    if points is None:
        return struct.pack('<BBQBI', ord('S'), VERSION, ident, 0, 0)
    points = np.asarray(points, dtype='<f4').reshape(-1, 3)
    return struct.pack('<BBQBI', ord('S'), VERSION, ident, 1, len(points)) + points.tobytes()
