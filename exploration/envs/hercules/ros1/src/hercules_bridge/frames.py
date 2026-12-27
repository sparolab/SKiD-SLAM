"""The one place where the simulator's axes become ROS axes (INTERFACE.md, Frames).

Simulator: world north-east-down with the map axes (x = map x, y = -map y, z = -map z), body and sensors forward-right-down.
ROS: map z up, body and sensors forward-left-up. The change is the same half turn about x for world, body and sensor."""
import numpy as np

FLIP = np.array([1.0, -1.0, -1.0])
FLIP_Q = np.array([1.0, 1.0, -1.0, -1.0])


def flip(v):
    """Vectors (..., 3): positions, velocities, rates, specific forces, points, commands; its own inverse."""
    v = np.asarray(v)
    return v * FLIP.astype(v.dtype if v.dtype.kind == 'f' else float)


def flip_quat(q):
    """Quaternions (..., 4) in w x y z, body -> world, in both conventions; its own inverse."""
    return np.asarray(q, dtype=float) * FLIP_Q


def rotate(q, v):
    """v rotated by the unit quaternion q = w x y z (body -> world)."""
    w, u = q[0], np.asarray(q[1:4])
    return v + 2.0 * np.cross(u, np.cross(u, v) + w * np.asarray(v))
