"""Estimated LiDAR(-inertial) odometry -> the interface gt_odom_bridge publishes (SKID_LIO_BACKEND=fastlio|kissicp|kissimu).

Input:  the backend's odometry of the level LiDAR/IMU reference frame (<robot>/velodyne) relative to its first pose
        (FAST-LIO: /Odometry, frame camera_init = first IMU frame; KISS-ICP: kiss_odom.py, first LiDAR frame;
        KISS-IMU: kiss_imu_node.py with ~frame first, the IMU frame at the first scan), and the gated IMU stream
        /<robot>/fastlio/imu (fastlio_cloud_filter opens it only after 1 s of measured stillness).
Output: /<robot>/fastlio/odometry  nav_msgs/Odometry camera_init -> body, the input pose unchanged (re-levelled with
        relevel_tau_s > 0, see Re-level), the stamp of its scan (see Stamps), twist in body axes from consecutive
        poses (the backends publish none, or their own convention);
        /<robot>/fastlio/gravity   gravity in camera_init from the mean of the first gravity_samples gated IMU samples
        (still by the gate), published with every odometry message, before it.
Stamps: the output carries the exact stamp of the gated scan it belongs to. A backend that round-trips the stamp
through float seconds can be 1 ns off (KISS-IMU: rospy.Time.from_sec truncates; about half of the 1 ms Gazebo stamps
come back 1 ns early), and aerial_sensor_bridge pairs scan and odometry by the exact nanosecond. So the adapter keeps
the stamps of the recent gated scans (header only) and snaps an odometry stamp within stamp_snap_s (1 ms, a hundredth
of the scan period) to that scan's stamp; one with no scan that close passes unchanged.
Re-level (relevel_tau_s > 0; SKID_R2_RELEVEL=on, default off = the pose passes unchanged): a backend's world frame
is not exactly the IMU frame of the standstill the gravity vector was measured in (FAST-LIO's first poses are already
rotated 0.2-0.6 deg against it, and its world tilts further in the first minutes of walking), so the level frame built
from that gravity vector is off by a constant 0.3-1.0 deg. Relevel takes that out with the accelerometer (see the
class). Output frames, stamps and the gravity topic are the same; camera_init then IS the frame whose gravity is the
published vector, for the whole run. The rotation is corrected by a tilt-only rotation D(t) and the position is
re-integrated from the backend's increments rotated by D(t), so an increment seen from the body is unchanged.
No Gazebo state is read: start pose, gravity and time all come from the robot's own sensors.
The ROS-free part (OdomAdapter) is unit-tested in test/odometry/test_lio_odom_adapter.py.
"""
import json
from collections import deque

import numpy as np
from scipy.spatial.transform import Rotation as Rot


def _rotate(q, v):
    """Rotate vector(s) v by quaternion(s) q = (x, y, z, w); arrays of shape (..., 4) and (..., 3)."""
    u, w = q[..., :3], q[..., 3:4]
    return v + 2.0 * np.cross(u, np.cross(u, v) + w * v)


def _multiply(a, b):
    """Quaternion product a * b, (x, y, z, w)."""
    return np.r_[a[3] * b[:3] + b[3] * a[:3] + np.cross(a[:3], b[:3]), a[3] * b[3] - a[:3] @ b[:3]]


def _shortest(a, b):
    """Quaternion of the smallest rotation taking unit vector a to unit vector b (they are never opposite here)."""
    q = np.r_[np.cross(a, b), 1.0 + a @ b]
    return q / np.linalg.norm(q)


class Relevel:
    """Running re-levelling of a LiDAR(-inertial) odometry with the accelerometer. ROS-free, numpy only.

    Over a time much longer than a stride the mean acceleration of the body is ~0 (its velocity is bounded), so the
    mean specific force, rotated into the backend's world with the backend's OWN rotation, is "up" in that world:
        u(t) = low-pass over tau_s of R_backend(t) f_imu(t)      (running mean until tau_s, then exponential; then
                                                                  once more over SMOOTH_S against the stride)
    Where u(t) leaves up_ref (the up direction of the published gravity vector), the backend's roll / pitch is off by
    exactly that rotation, and D(t) = smallest rotation u(t) -> up_ref removes it:
        R_out = D R_backend                  tilt only: the axis of D is perpendicular to up_ref (horizontal)
        p_out += D (p_k - p_k-1)             increments: a later correction never moves an earlier position, and
                                             R_out^T dp_out = R_backend^T dp, the backend's own body-frame step
    What it cannot see: a mean acceleration over tau_s that is not zero. A speed change dv inside the window tilts
    "up" by at most dv / (tau_s g): 0.3 m/s -> 0.09 deg at 20 s, 0.18 deg for a full reversal; walking a circle at v
    and yaw rate w, v w / (g sqrt(1 + (w tau_s)^2)) <= v / (g tau_s), the same 0.09 deg (0.13 deg while the first
    window fills). A turn on the spot costs nothing. (Subtracting the backend's own path acceleration was tried on three recorded runs and changed the mean
    error by +-0.02 deg, so it is not done.)
    Start: the correction is blended in with weight w = min(1, window / tau_s). It starts at identity (the first
    output pose is the backend's first pose) and nothing jumps when the average settles; the error a short average
    adds while walking falls as 1 / window, so the blended error stays bounded from the first sample.
    The gyro is NOT used. The LiDAR registration is the fast attitude source and the accelerometer the slow one; a
    gyro-propagated attitude (complementary / Mahony filter) would need the angular rate to agree with the motion, and
    the simulated ANYmal IMU's rate (Gazebo's link twist) does not while trotting: mean -0.002..-0.004 rad/s about
    body y against the pose derivative, which left such a filter at 0.7-0.8 deg mean tilt error in replay.
    Inputs are only the gated IMU's specific force and the backend's own poses: no IMU orientation field, no GT.
    """

    SMOOTH_S = 2.0       # second, short low-pass on u: without it the stride (2.5 Hz) moves the correction by 0.04 deg
                         # from one scan to the next (p95 0.10), noise in the scan-to-scan rotation; with it 0.002
                         # (p95 0.004), the tilt error the same (three replays)
    MIN_FORCE = 1.0      # m/s^2: a mean specific force shorter than this has no direction (the gate's startup value)
    MAX_IMU_STEP_S = 0.05   # a gap between IMU samples counts at most this long (the gate's maximum_initial_imu_gap_s)
    FIRST_SPAN_NS = 100000000   # IMU samples up to one scan period before the first pose belong to it

    def __init__(self, tau_s, history=4000):
        self.tau = float(tau_s)
        if not (np.isfinite(self.tau) and self.tau > 0):
            raise ValueError("relevel_tau_s must be > 0")
        self.up_ref = None                     # unit vector: up in camera_init = -gravity / |gravity|
        self.imu = deque(maxlen=int(history))  # (stamp_ns, specific force) not yet used; 20 s at 200 Hz
        self.prev = None                       # (stamp_ns, P, Q) last backend pose
        self.u = None                          # averaged specific force in the backend's world
        self.smooth = None                     # u once more through SMOOTH_S: the vector the correction uses
        self.window = 0.0                      # seconds averaged so far
        self.last_imu = None                   # stamp_ns of the last IMU sample used
        self.D = np.array([0.0, 0.0, 0.0, 1.0])
        self.P = None                          # corrected position
        self.weight = 0.0
        self.poses = self.used = self.late = self.held = 0

    def set_reference(self, up):
        up = np.asarray(up, dtype=float)
        self.up_ref = up / np.linalg.norm(up)

    def add_imu(self, stamp_ns, force):
        self.imu.append((int(stamp_ns), np.asarray(force, dtype=float)))

    def correct(self, stamp_ns, P, Q):
        """One backend pose (stamp ns, position, unit quaternion xyzw) -> the re-levelled (position, quaternion).
        Uses the IMU samples stamped up to this pose that have arrived; a later arrival goes into the next pose."""
        stamp_ns = int(stamp_ns)
        Q = Q / np.linalg.norm(Q)
        if self.prev is None:
            t0, P0, Q0 = stamp_ns - self.FIRST_SPAN_NS, P, Q
            self.P = P.copy()
            while self.imu and self.imu[0][0] <= t0:
                self.imu.popleft()
        else:
            t0, P0, Q0 = self.prev
        stamps, forces = [], []
        while self.imu and self.imu[0][0] <= stamp_ns:
            t, f = self.imu.popleft()
            if self.last_imu is not None and t <= self.last_imu:
                continue                                   # a repeated or regressed IMU stamp
            stamps.append(t)
            forces.append(f)
        if stamps:
            stamps = np.array(stamps, dtype=np.int64)
            self.late += int(np.count_nonzero(stamps <= t0)) if self.prev is not None else 0
            s = np.clip((stamps - t0) / float(stamp_ns - t0), 0.0, 1.0)[:, None]
            Q1 = Q if Q0 @ Q >= 0 else -Q
            q = Q0 + s * (Q1 - Q0)                         # poses one scan apart: nlerp is exact to ~1e-6 rad
            world = _rotate(q / np.linalg.norm(q, axis=1)[:, None], np.array(forces))
            for t, f in zip(stamps, world):
                if self.u is None:
                    self.u = f.copy()
                    self.smooth = f.copy()
                else:
                    dt = min((t - self.last_imu) * 1e-9, self.MAX_IMU_STEP_S)
                    self.window += dt
                    self.u += dt / min(self.window + dt, self.tau) * (f - self.u)   # running mean, then exponential
                    self.smooth += dt / min(self.window + dt, self.SMOOTH_S) * (self.u - self.smooth)
                self.last_imu = int(t)
            self.used += len(stamps)
        self.weight = min(1.0, self.window / self.tau)
        ok = False
        if self.u is not None:
            norm = np.linalg.norm(self.smooth)
            if norm >= self.MIN_FORCE:
                blended = (1.0 - self.weight) * self.up_ref + self.weight * self.smooth / norm
                if blended @ self.up_ref > 0.5:
                    self.D = _shortest(blended / np.linalg.norm(blended), self.up_ref)
                    ok = True
        self.held += 0 if ok else 1                        # the previous correction is kept
        if self.prev is not None:
            self.P = self.P + _rotate(self.D, P - P0)
        self.prev = (stamp_ns, P, Q)
        self.poses += 1
        out = _multiply(self.D, Q)
        return self.P.copy(), out / np.linalg.norm(out)

    def status(self):
        """What the filter is doing now (one line of <robot>_relevel_status.jsonl every 10 s)."""
        vector = 2.0 * np.arctan2(np.linalg.norm(self.D[:3]), self.D[3]) * self.D[:3] / max(np.linalg.norm(self.D[:3]), 1e-300)
        target = 0.0
        if self.smooth is not None and np.linalg.norm(self.smooth) >= self.MIN_FORCE:
            target = float(np.degrees(np.arccos(np.clip(self.smooth @ self.up_ref / np.linalg.norm(self.smooth), -1.0, 1.0))))
        return {"correction_deg": float(np.degrees(np.linalg.norm(vector))),
                "correction_rotvec_deg": [float(x) for x in np.degrees(vector)],
                "target_deg": target, "weight": float(self.weight), "window_s": float(self.window),
                "tau_s": self.tau, "mean_force_mps2": None if self.u is None else float(np.linalg.norm(self.u)),
                "poses": self.poses, "imu_used": self.used, "imu_late": self.late, "held": self.held}


class OdomAdapter:
    """Gravity from still IMU samples, and the GT-bridge odometry contract from a backend's pose stream."""

    def __init__(self, gravity_samples=200, stamp_snap_s=1e-3, scan_history=100, relevel_tau_s=0.0):
        self.need = int(gravity_samples)
        self.relevel = Relevel(relevel_tau_s) if relevel_tau_s else None    # 0 = off: poses pass unchanged
        self.acc = []
        self.gravity = None    # np.array(3), gravity in camera_init (= -mean specific force at rest)
        self.last = None       # (stamp_ns, P, R) of the last accepted pose
        self.snap_ns = int(round(stamp_snap_s * 1e9))
        self.scans = deque(maxlen=int(scan_history))   # stamps (ns) of the recent gated scans
        self.snapped = 0       # odometry stamps moved onto a scan stamp
        self.unmatched = 0     # odometry stamps with no scan within snap_ns (passed unchanged)
        self.reason = ""

    def add_scan_stamp(self, stamp_ns):
        self.scans.append(int(stamp_ns))

    def snap(self, stamp_ns):
        """The stamp of the recent scan nearest to stamp_ns if within snap_ns, else stamp_ns."""
        stamp_ns = int(stamp_ns)
        best = min(self.scans, key=lambda s: abs(s - stamp_ns), default=None)
        if best is not None and abs(best - stamp_ns) <= self.snap_ns:
            if best != stamp_ns:
                self.snapped += 1
            return best
        self.unmatched += 1
        return stamp_ns

    def add_imu(self, acceleration, stamp_ns=None):
        """One gated IMU specific force sample. Returns True once, when gravity becomes fixed. With the re-level on,
        every sample (stamp_ns: its header stamp) also goes to the running average."""
        if self.relevel is not None and stamp_ns is not None:
            a = np.asarray(acceleration, dtype=float)
            if a.shape == (3,) and np.all(np.isfinite(a)):
                self.relevel.add_imu(stamp_ns, a)
        if self.gravity is not None:
            return False
        a = np.asarray(acceleration, dtype=float)
        if a.shape == (3,) and np.all(np.isfinite(a)):
            self.acc.append(a)
        if len(self.acc) >= self.need:
            self.gravity = -np.mean(self.acc, 0)
            if self.relevel is not None:
                self.relevel.set_reference(-self.gravity)
            return True
        return False

    def add_pose(self, stamp_ns, position, quaternion_xyzw):
        """One backend pose, stamp in integer nanoseconds. Returns None (held / dropped, with the reason in
        self.reason) or a dict with stamp_ns (snapped to its scan), position, quaternion (xyzw; unchanged, or
        re-levelled with relevel_tau_s > 0), linear and angular body-frame twist of the output poses and gravity."""
        if self.gravity is None:
            self.reason = "no_gravity"
            return None
        P = np.asarray(position, dtype=float)
        Q = np.asarray(quaternion_xyzw, dtype=float)
        if not (np.all(np.isfinite(P)) and np.all(np.isfinite(Q)) and abs(np.linalg.norm(Q) - 1) < 0.01):
            self.reason = "non_finite"
            return None
        t = self.snap(stamp_ns)
        if self.last is not None and t <= self.last[0]:
            self.reason = "stamp_not_increasing"
            return None
        if self.relevel is not None:
            P, Q = self.relevel.correct(t, P, Q)
        R = Rot.from_quat(Q)
        v = np.zeros(3)
        w = np.zeros(3)
        if self.last is not None:
            t0, P0, R0 = self.last
            dt = (t - t0) * 1e-9
            v = R.inv().apply(P - P0) / dt
            w = (R0.inv() * R).as_rotvec() / dt
        self.last = (t, P, R)
        self.reason = ""
        return {"stamp_ns": t, "position": P, "quaternion": Q, "linear": v, "angular": w, "gravity": self.gravity.copy()}


class ForceLog:
    """Log only (SKID_LIO_FORCE_LOG, ~force_log): per published pose, thus at every keyframe's stamp too, one JSON line with the
    mean specific force of the IMU samples since the pose before and the attitude: at rest, attitude * force - (0, 0, |g|) turned
    into camera_init's up is the tilt error of the odometry. (The published gravity is the vector of the first standstill and never
    changes.) Nothing in it is read back."""

    def __init__(self):
        self.sum, self.n = np.zeros(3), 0
        self.mean, self.used = np.zeros(3), 0      # of the last line, for TiltLine

    def add(self, acceleration):
        self.sum += acceleration
        self.n += 1

    def line(self, stamp_ns, quaternion_xyzw):
        self.mean, self.used = self.sum / max(self.n, 1), self.n
        row = dict(t=stamp_ns * 1e-9, n=self.n, f=[round(float(x), 5) for x in self.mean],
                   q=[round(float(x), 7) for x in quaternion_xyzw])
        self.sum, self.n = np.zeros(3), 0
        return json.dumps(row) + "\n"


class TiltLine:
    """Log only, with the force log: does the attitude still agree with the measured gravity?  The IMU's specific force turned
    into camera_init by the attitude, averaged over WINDOW_S, points along -gravity (the vector of the first standstill) while roll
    and pitch are right.  One report when the angle passes LIMIT_DEG, one when it is back under BACK_DEG.  Nothing reads it back:
    no pose, topic or timing of the odometry depends on it.

    LIMIT_DEG was fixed on 30 December 2026 from five runs of the ANYmal only: one jump of BIEVR-LIO (30.6 deg) and four runs
    without one (at most 2.4 deg).  It cannot see a jump of the position or of the heading alone."""

    WINDOW_S, LIMIT_DEG, BACK_DEG = 2.0, 5.0, 2.5

    def __init__(self):
        self.rows, self.over, self.count, self.largest = deque(), False, 0, 0.0

    def add(self, stamp_ns, force, samples, quaternion_xyzw, gravity):
        """One pose and the mean force since the pose before. Returns None or ("over" | "back", deg)."""
        if samples:
            self.rows.append((int(stamp_ns), samples * _rotate(np.asarray(quaternion_xyzw, dtype=float), np.asarray(force)), samples))
        while self.rows and self.rows[0][0] <= stamp_ns - self.WINDOW_S * 1e9:
            self.rows.popleft()
        if not self.rows or stamp_ns - self.rows[0][0] < 0.9 * self.WINDOW_S * 1e9:
            return None                                    # the window is not full yet, or the IMU has a gap
        up = sum(r[1] for r in self.rows)
        size = np.linalg.norm(up) * np.linalg.norm(gravity)
        if not size > 0:
            return None
        deg = float(np.degrees(np.arccos(np.clip(-(up @ gravity) / size, -1.0, 1.0))))
        self.largest = max(self.largest, deg)
        if not self.over and deg > self.LIMIT_DEG:
            self.over, self.count = True, self.count + 1
            return "over", deg
        if self.over and deg < self.BACK_DEG:
            self.over = False
            return "back", deg
        return None
