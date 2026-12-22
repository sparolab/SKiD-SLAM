#!/usr/bin/env python3
"""FAST-LIO + Holistic Fusion (SKID_R2_LIO_BACKEND=fastlio_hf): HF's real-time smoother pose, re-expressed in FAST-LIO's
camera_init frame and carried to each scan stamp, as the backend odometry the lio_odom_adapter expects.

Inputs:
  fastlio_topic  nav_msgs/Odometry camera_init -> body from FAST-LIO (T_C_B(t_s), body = level <robot>/velodyne = the IMU
                 frame, identity extrinsic; one per gated scan, stamp = scan stamp).
  hf_topic       nav_msgs/Odometry world_holistic_fusion_ -> hf_imu from HF's real-time smoother
                 (/holistic_fusion/opt_odometry_world_imu, gate addendum I/J; T_W_I(t_k) at HF state times t_k, which are
                 IMU stamps on HF's 25 Hz state grid, not scan stamps). hf_imu = hf_lidar = the FAST-LIO body frame
                 (identity static TFs in lio_backend.launch), so T_W_I and T_C_B are the same physical frame expressed in
                 two fixed frames: W (gravity-aligned, zero yaw and position of hf_base at HF's start) and C (camera_init,
                 FAST-LIO's first IMU frame).
Output:
  output_topic   nav_msgs/Odometry camera_init -> body, one per FAST-LIO pose, same stamp (exact scan stamp), pose
                 T_out(t_s) = Corr * T_C_B(t_s), where
                   A    = T_C_B(t_k0) * T_W_I(t_k0)^-1                (fixed once, at the first HF state t_k0)
                   Corr = A * T_W_I(t_k) * T_C_B(t_k)^-1               (the newest HF state t_k)
                 T_C_B(t_k) is FAST-LIO interpolated at t_k (linear position, slerp rotation). So
                   T_out(t_s) = A * T_W_I(t_k) * [T_C_B(t_k)^-1 T_C_B(t_s)]:
                 HF's smoothed pose at t_k (in camera_init) carried to the scan stamp by FAST-LIO's own relative motion
                 over t_k -> t_s (well under 0.2 s). Corr = I at the anchor, so the switch from FAST-LIO to HF does not
                 jump. Before the first HF state Corr = I (FAST-LIO passes through); if HF stops, the last Corr is held
                 (FAST-LIO relative motion continues) and a warning is logged. Twist is left to lio_odom_adapter.
No Gazebo state is read. The ROS-free part (HfFuser) is unit-tested in test/test_hf_odom_fuser.py.
This is the one relay/fuser of fastlio_hf. It keeps the behaviour of IDEA Manager's hf_relay.py (kissimu-dev 6787eaf =
KISS-IMU 1842f53 tools/legged/hf/hf_relay.py): FAST-LIO passes through until HF is up, FAST-LIO's exact stamp, frames and
rate are kept, and HF is re-anchored to FAST-LIO's frame at the first HF sample (A above = hf_relay's C). It differs where
hf_relay would jump or lag: (1) after the anchor, a missing nearby HF sample holds the last correction instead of
passing the raw FAST-LIO pose through (which would switch frames back and forth by the accumulated drift); (2) HF states
are used when they arrive (HF lags its stamps) by carrying the newest one to the scan stamp with FAST-LIO's relative
motion, instead of requiring an HF sample within 20 ms of the scan; (3) the default HF input is the real-time smoother
(opt_, the method gate addendum I/J evaluated); SKID_HF_OUTPUT=est selects est_, the IMU-rate estimate hf_relay used.
The 2.9-3.1 m ATE once measured for est_ came from est_ states published before HF was initialised; with those dropped
(SKID_HF_INIT_GATE=on) est_ and opt_ agree within 1-2 cm (IDEA Manager's recordings).
"""
from collections import deque

import numpy as np
from scipy.spatial.transform import Rotation as Rot, Slerp


def _as_matrix(r):
    return r.as_matrix() if hasattr(r, "as_matrix") else r.as_dcm()   # scipy < 1.4 (focal 1.3.3): as_dcm


def _from_matrix(m):
    return Rot.from_matrix(m) if hasattr(Rot, "from_matrix") else Rot.from_dcm(m)


def rot_angle(m):
    """Rotation angle (rad) of a 3x3 rotation matrix."""
    return float(np.linalg.norm(_from_matrix(m).as_rotvec()))


def make_T(position, quaternion_xyzw):
    T = np.eye(4)
    T[:3, :3] = _as_matrix(Rot.from_quat(quaternion_xyzw))
    T[:3, 3] = position
    return T


def inv_T(T):
    Ti = np.eye(4)
    Ti[:3, :3] = T[:3, :3].T
    Ti[:3, 3] = -T[:3, :3].T @ T[:3, 3]
    return Ti


def split_T(T):
    return T[:3, 3].copy(), _from_matrix(T[:3, :3]).as_quat()


def mean_T(Ts):
    """Mean of rigid transforms that are close to each other: rotation = the eigenvector mean of the quaternions
    (sign-free), translation = the per-axis median (robust to a few outliers)."""
    Q = np.array([_from_matrix(T[:3, :3]).as_quat() for T in Ts])
    w, v = np.linalg.eigh(Q.T @ Q)
    T = np.eye(4)
    T[:3, :3] = _as_matrix(Rot.from_quat(v[:, -1] / np.linalg.norm(v[:, -1])))
    T[:3, 3] = np.median(np.array([X[:3, 3] for X in Ts]), axis=0)
    return T


def level_T(A, up_c, pivot_w):
    """A (T_C_W, W gravity-aligned: its z is up) with its roll/pitch replaced by gravity: the smallest rotation is
    applied that takes W's z axis, as A maps it into C, onto up_c (up in C, unit), so the yaw of A is kept. The
    translation is set so that the W point pivot_w maps to the same C point as before (no position step there)."""
    z = A[:3, 2]
    axis = np.cross(z, up_c)
    s_, c_ = float(np.linalg.norm(axis)), float(np.dot(z, up_c))
    R_al = np.eye(3) if s_ < 1e-12 else _as_matrix(Rot.from_rotvec(axis / s_ * np.arctan2(s_, c_)))
    T = np.eye(4)
    T[:3, :3] = R_al @ A[:3, :3]
    T[:3, 3] = A[:3, :3] @ pivot_w + A[:3, 3] - T[:3, :3] @ pivot_w
    return T


def _finite_pose(position, quaternion_xyzw):
    p = np.asarray(position, dtype=float)
    q = np.asarray(quaternion_xyzw, dtype=float)
    return (p.shape == (3,) and q.shape == (4,) and np.all(np.isfinite(p)) and np.all(np.isfinite(q))
            and abs(np.linalg.norm(q) - 1) < 0.01)


class HfFuser:
    """FAST-LIO poses (scan stamps) + HF real-time smoother poses (state stamps) -> HF-corrected poses at scan stamps."""

    def __init__(self, history_s=10.0, jump_m=1.0, jump_rad=0.2, require_init=False, restart_gap_s=0.0,
                 settle_s=0.0, settle_rad=0.005, settle_m=0.05, settle_max_s=30.0, level=False,
                 fallback_gap_s=0.0):
        self.history_ns = int(history_s * 1e9)
        self.jump_m = float(jump_m)
        self.jump_rad = float(jump_rad)
        self.fl = deque()           # (t_ns, T_C_B) FAST-LIO, increasing stamps
        self.pending = deque()      # (t_ns, T_W_I) HF states newer than the newest FAST-LIO pose
        self.A = None               # T_C_W, fixed at the first HF state
        self.corr = np.eye(4)       # Corr, left-multiplied onto FAST-LIO
        self.corr_stamp_ns = None   # t_k of the newest HF state used
        self.hf_used = 0
        self.hf_dropped_old = 0     # HF states older than the FAST-LIO history (cannot be interpolated)
        self.hf_dropped_bad = 0
        self.fl_dropped = 0         # non-finite or non-increasing FAST-LIO poses
        self.jumps = 0              # Corr updates beyond jump_m / jump_rad from the previous Corr
        self.ready_ns = None if require_init else -1   # HF counts as initialised from this stamp on (see set_ready)
        self.hf_before_init = 0     # HF states ignored because HF was not initialised yet
        # SKID_HF_RESPAWN: HF is respawned after a crash and starts again in a NEW world frame W'. An HF stamp gap above
        # restart_gap_s (> 0) marks a restart: pending states are dropped, the init gate (require_init) waits for HF's
        # next first smoother state, the last Corr is held meanwhile (FAST-LIO relative motion), and at the first state
        # after it A is re-anchored as A' = Corr_held * T_C_B(t_k) * T_W'_I(t_k)^-1, so Corr continues without a jump.
        self.require_init = bool(require_init)
        self.restart_gap_ns = int(float(restart_gap_s) * 1e9)
        self.last_hf_ns = None      # newest HF stamp received (gated or not)
        self.reanchor = False
        self.restarts = 0
        # SKID_HF_ANCHOR_SETTLE_S (settle_s > 0; 0 = the single-sample anchor above): HF's first states are taken while
        # it still converges, and a single-sample A freezes that attitude error into the whole run (the ANYmal's map
        # tilt jumped from under 1 deg to 2-3.6 deg at HF's hand-over, 31.4 s, in m9zmUP / p3WO9U / ivZLNc / 4nZ5N3).
        # With it A is taken only once the candidates A_k = [Corr_held] * T_C_B(t_k) * T_W_I(t_k)^-1 of the last
        # settle_s agree within settle_rad / settle_m of their mean (HF and FAST-LIO then describe the same motion),
        # and A is that mean. Until then the output is FAST-LIO (first anchor) or the held correction (after a
        # restart). settle_max_s without agreement: the newest window's mean is taken and counted (settle_timeouts).
        self.settle_ns = int(float(settle_s) * 1e9)
        self.settle_rad = float(settle_rad)
        self.settle_m = float(settle_m)
        self.settle_max_ns = int(float(settle_max_s) * 1e9)
        # SKID_HF_ANCHOR_LEVEL (level, with settle_s > 0): HF's world W is gravity-aligned, so only yaw and position
        # are taken from the window; A's roll/pitch come from the gravity direction in camera_init (set_gravity: the
        # still-IMU gravity the gravity adapter latches; camera_init itself is not level). The output's tilt is then
        # HF's own, not FAST-LIO's at the anchor. The output position does not step at the anchor (pivot = the window's
        # mean HF position); its attitude steps by the HF - FAST-LIO roll/pitch difference there (well under 1 deg).
        self.level = bool(level)
        # SKID_HF_FALLBACK (fallback_gap_s > 0): HF is not respawned. Once HF has been anchored and its newest state is
        # fallback_gap_s older than FAST-LIO, HF counts as dead: Corr is frozen at its last value for the rest of the
        # run (the output continues from the last fused pose as FAST-LIO's motion) and later HF states are ignored. A
        # respawned HF re-initialises its biases and attitude from the moving IMU (run 4nZ5N3: 6 m of error).
        self.fallback_gap_ns = int(float(fallback_gap_s) * 1e9)
        self.fallback_ns = None     # FAST-LIO stamp at which the fallback began
        self.hf_after_fallback = 0
        self.up_c = None            # up in camera_init (unit)
        self.level_waits = 0        # settled windows not used because gravity was not known yet
        self.level_rad = None       # roll/pitch change the levelling made to the window's A
        self.cand = deque()         # (t_ns, A_k, HF position in W) while settling
        self.settle_start_ns = None
        self.settle_spread = None   # (rad, m) of the window A was taken from
        self.settle_timeouts = 0
        self.hf_settling = 0        # HF states used only as anchor candidates

    # FAST-LIO at time t (ns) by interpolation between bracketing poses; None if t is outside the buffer
    def fastlio_at(self, t_ns):
        if not self.fl or t_ns < self.fl[0][0] or t_ns > self.fl[-1][0]:
            return None
        lo, hi = 0, len(self.fl) - 1
        while hi - lo > 1:
            mid = (lo + hi) // 2
            if self.fl[mid][0] <= t_ns:
                lo = mid
            else:
                hi = mid
        t0, T0 = self.fl[lo]
        t1, T1 = self.fl[hi]
        if t_ns == t0 or t1 == t0:
            return T0.copy()
        if t_ns == t1:
            return T1.copy()
        a = (t_ns - t0) / float(t1 - t0)
        rots = _from_matrix(np.stack([T0[:3, :3], T1[:3, :3]]))
        T = np.eye(4)
        T[:3, :3] = _as_matrix(Slerp([0.0, 1.0], rots)([a]))[0]
        T[:3, 3] = (1 - a) * T0[:3, 3] + a * T1[:3, 3]
        return T

    def _use_hf(self, t_ns, T_W_I):
        T_C_B = self.fastlio_at(t_ns)
        if T_C_B is None:
            self.hf_dropped_old += 1
            return
        if self.A is None or self.reanchor:
            A_k = (self.corr if self.A is not None else np.eye(4)) @ T_C_B @ inv_T(T_W_I)
            if self.settle_ns > 0:
                A_k = self._settled(t_ns, A_k, T_W_I[:3, 3].copy())
                if A_k is None:
                    self.hf_settling += 1
                    return      # Corr stays: FAST-LIO passes through, or the held correction after a restart
            self.A = A_k
        self.reanchor = False
        corr = self.A @ T_W_I @ inv_T(T_C_B)
        d = inv_T(self.corr) @ corr
        if np.linalg.norm(d[:3, 3]) > self.jump_m or rot_angle(d[:3, :3]) > self.jump_rad:
            self.jumps += 1
        self.corr = corr
        self.corr_stamp_ns = t_ns
        self.hf_used += 1

    def set_gravity(self, gravity_xyz):
        """Gravity in camera_init (m/s^2, pointing down); the first finite value is kept."""
        g = np.asarray(gravity_xyz, dtype=float)
        if self.up_c is None and g.shape == (3,) and np.all(np.isfinite(g)) and np.linalg.norm(g) > 1.0:
            self.up_c = -g / np.linalg.norm(g)

    def _settled(self, t_ns, A_k, p_w):
        """The anchor once HF has converged: the mean of the last settle_s of candidates when they agree, else None."""
        if self.settle_start_ns is None:
            self.settle_start_ns = t_ns
        # At most 100 candidates per window: HF publishes at IMU rate, and a mean over every state at every state
        # starved this node (run 5uj2Nf: the output stalled and the anchor came 100 s late).
        if self.cand and t_ns - self.cand[-1][0] < self.settle_ns // 100:
            return None
        self.cand.append((t_ns, A_k, p_w))
        while self.cand and self.cand[0][0] < t_ns - self.settle_ns:
            self.cand.popleft()
        late = t_ns - self.settle_start_ns >= self.settle_max_ns
        if len(self.cand) < 5 or (t_ns - self.settle_start_ns < self.settle_ns and not late):
            return None         # the window is not full yet
        A = mean_T([c[1] for c in self.cand])
        rad = max(rot_angle(A[:3, :3].T @ c[1][:3, :3]) for c in self.cand)
        m = max(float(np.linalg.norm(c[1][:3, 3] - A[:3, 3])) for c in self.cand)
        if (rad > self.settle_rad or m > self.settle_m) and not late:
            return None
        if self.level:
            if self.up_c is None:
                self.level_waits += 1
                return None     # gravity not known yet: keep settling
            A0 = A
            A = level_T(A, self.up_c, np.mean(np.array([c[2] for c in self.cand]), axis=0))
            self.level_rad = rot_angle(A0[:3, :3].T @ A[:3, :3])
        if rad > self.settle_rad or m > self.settle_m:
            self.settle_timeouts += 1
        self.settle_spread = (rad, m)
        self.cand.clear()
        self.settle_start_ns = None
        return A

    def set_ready(self, t_ns):
        """HF is initialised from t_ns on (its first smoother-output state). Before that HF publishes states at the
        base->imu offset that are not a pose (gate addendum J); anchoring A on one offsets the whole run."""
        if self.ready_ns is None:
            self.ready_ns = int(t_ns)

    def add_hf(self, t_ns, position, quaternion_xyzw):
        """One HF real-time smoother state (world -> imu). Used once FAST-LIO covers its stamp and HF is initialised."""
        if not _finite_pose(position, quaternion_xyzw):
            self.hf_dropped_bad += 1
            return
        t_ns = int(t_ns)
        if self.fallback_ns is not None:
            self.hf_after_fallback += 1
            return
        if (self.restart_gap_ns > 0 and self.last_hf_ns is not None and self.A is not None
                and t_ns - self.last_hf_ns > self.restart_gap_ns):
            self.restart()
        if self.last_hf_ns is None or t_ns > self.last_hf_ns:
            self.last_hf_ns = t_ns
        if self.ready_ns is None or t_ns < self.ready_ns:
            self.hf_before_init += 1
            return
        if self.corr_stamp_ns is not None and t_ns <= self.corr_stamp_ns:
            return   # older than the state already in use
        T = make_T(position, quaternion_xyzw)
        if self.fl and t_ns <= self.fl[-1][0]:
            self._use_hf(t_ns, T)
        else:
            self.pending.append((t_ns, T))

    def restart(self):
        """HF restarted (SKID_HF_RESPAWN): hold Corr, re-gate, re-anchor A at the next used state."""
        self.restarts += 1
        self.pending.clear()
        self.cand.clear()
        self.settle_start_ns = None
        self.reanchor = True
        if self.require_init:
            self.ready_ns = None

    def add_fastlio(self, t_ns, position, quaternion_xyzw):
        """One FAST-LIO pose (scan stamp). Returns (t_ns, position, quaternion_xyzw) of the output pose, or None."""
        t_ns = int(t_ns)
        if not _finite_pose(position, quaternion_xyzw) or (self.fl and t_ns <= self.fl[-1][0]):
            self.fl_dropped += 1
            return None
        T = make_T(position, quaternion_xyzw)
        self.fl.append((t_ns, T))
        while self.fl and self.fl[0][0] < t_ns - self.history_ns:
            self.fl.popleft()
        while self.pending and self.pending[0][0] <= t_ns:
            self._use_hf(*self.pending.popleft())
        if (self.fallback_gap_ns > 0 and self.fallback_ns is None and self.A is not None
                and self.last_hf_ns is not None and t_ns - self.last_hf_ns > self.fallback_gap_ns):
            self.fallback_ns = t_ns
            self.pending.clear()
        p, q = split_T(self.corr @ T)
        return t_ns, p, q

    def hf_age_s(self, t_ns):
        return None if self.corr_stamp_ns is None else (int(t_ns) - self.corr_stamp_ns) * 1e-9


def main():
    import rospy
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Odometry

    rospy.init_node("hf_odom_fuser")
    robot = rospy.get_param("~robot")
    stale_s = float(rospy.get_param("~hf_stale_s", 2.0))
    init_topic = rospy.get_param("~hf_init_topic", "")   # SKID_HF_INIT_GATE: HF ready at its first state here
    core = HfFuser(rospy.get_param("~history_s", 10.0), rospy.get_param("~jump_m", 1.0),
                   rospy.get_param("~jump_rad", 0.2), require_init=bool(init_topic),
                   restart_gap_s=rospy.get_param("~restart_gap_s", 0.0),   # SKID_HF_RESPAWN
                   settle_s=rospy.get_param("~settle_s", 0.0),             # SKID_HF_ANCHOR_SETTLE_S
                   settle_rad=rospy.get_param("~settle_rad", 0.005), settle_m=rospy.get_param("~settle_m", 0.05),
                   settle_max_s=rospy.get_param("~settle_max_s", 30.0),
                   level=rospy.get_param("~level", False),                 # SKID_HF_ANCHOR_LEVEL
                   fallback_gap_s=rospy.get_param("~fallback_gap_s", 0.0))  # SKID_HF_FALLBACK
    pub = rospy.Publisher(rospy.get_param("~output_topic", "/%s/lio_core/odometry" % robot), Odometry, queue_size=20)
    cpub = rospy.Publisher(rospy.get_param("~correction_topic", "/%s/lio_core/hf/correction" % robot), PoseStamped,
                           queue_size=5)
    state = {"jumps": 0, "warned_wait": False, "restarts": 0, "anchors": 0, "settling": False}

    def on_hf(m):
        p = m.pose.pose.position
        q = m.pose.pose.orientation
        first = core.A is None
        core.add_hf(m.header.stamp.to_nsec(), (p.x, p.y, p.z), (q.x, q.y, q.z, q.w))
        if core.restarts != state["restarts"]:
            state["restarts"] = core.restarts
            rospy.logwarn("hf_odom_fuser %s: HF restarted at t=%.3f (%d so far): holding the correction, re-anchoring at "
                          "HF's next state", robot, m.header.stamp.to_sec(), core.restarts)
        if core.settle_ns > 0:
            if core.cand and not state["settling"]:
                state["settling"] = True
                rospy.loginfo("hf_odom_fuser %s: HF states arrive (t=%.3f); waiting for HF to settle before anchoring "
                              "(%.1f s within %.4f rad / %.3f m)", robot, m.header.stamp.to_sec(), core.settle_ns * 1e-9,
                              core.settle_rad, core.settle_m)
            if state["settling"] and not core.cand and core.settle_spread is not None:
                state["settling"] = False
                state["anchors"] += 1
                (rospy.logwarn if core.settle_timeouts else rospy.loginfo)(
                    "hf_odom_fuser %s: anchor %d taken at t=%.3f from a settled window: spread %.4f rad / %.3f m, "
                    "timeouts %d, levelled by %s rad", robot, state["anchors"], m.header.stamp.to_sec(),
                    core.settle_spread[0], core.settle_spread[1], core.settle_timeouts,
                    "%.4f" % core.level_rad if core.level_rad is not None else "-")
        if first and core.A is not None:
            pa, qa = split_T(core.A)
            rospy.loginfo("hf_odom_fuser %s: anchored HF world in camera_init at t=%.3f: t=%s rpy=%s", robot,
                          core.corr_stamp_ns * 1e-9, np.round(pa, 3),
                          np.round(Rot.from_quat(qa).as_euler("xyz"), 4))

    def on_fastlio(m):
        p = m.pose.pose.position
        q = m.pose.pose.orientation
        out = core.add_fastlio(m.header.stamp.to_nsec(), (p.x, p.y, p.z), (q.x, q.y, q.z, q.w))
        if out is None:
            rospy.logwarn_throttle(5.0, "hf_odom_fuser %s: FAST-LIO pose dropped (non-finite or stamp not increasing)",
                                   robot)
            return
        t_ns, pos, quat = out
        age = core.hf_age_s(t_ns)
        if core.fallback_ns is not None:
            if not state.get("fallback"):
                state["fallback"] = True
                rospy.logerr("hf_odom_fuser %s: EVENT hf_fallback at t=%.3f: no HF state for %.1f s (last at t=%.3f); "
                             "HF counts as dead, FAST-LIO continues from the last fused pose for the rest of the run",
                             robot, core.fallback_ns * 1e-9, (core.fallback_ns - core.last_hf_ns) * 1e-9,
                             core.last_hf_ns * 1e-9)
        elif age is None:
            if not state["warned_wait"]:
                rospy.loginfo("hf_odom_fuser %s: no HF state yet; FAST-LIO passes through", robot)
                state["warned_wait"] = True
        elif age > stale_s:
            rospy.logwarn_throttle(5.0, "hf_odom_fuser %s: newest HF state is %.2f s old; holding its correction",
                                   robot, age)
        if core.jumps != state["jumps"]:
            state["jumps"] = core.jumps
            rospy.logwarn("hf_odom_fuser %s: HF correction jumped (%d so far)", robot, core.jumps)
        o = Odometry()
        o.header.stamp = rospy.Time(t_ns // 1000000000, t_ns % 1000000000)
        o.header.frame_id = "camera_init"
        o.child_frame_id = "body"
        o.pose.pose.position.x, o.pose.pose.position.y, o.pose.pose.position.z = pos
        (o.pose.pose.orientation.x, o.pose.pose.orientation.y, o.pose.pose.orientation.z,
         o.pose.pose.orientation.w) = quat
        pub.publish(o)
        c = PoseStamped()
        c.header = o.header
        cp, cq = split_T(core.corr)
        c.pose.position.x, c.pose.position.y, c.pose.position.z = cp
        c.pose.orientation.x, c.pose.orientation.y, c.pose.orientation.z, c.pose.orientation.w = cq
        cpub.publish(c)

    def report(_):
        rospy.loginfo("hf_odom_fuser %s: hf_used=%d hf_dropped_old=%d hf_dropped_bad=%d fl_dropped=%d jumps=%d "
                      "hf_before_init=%d hf_restarts=%d hf_settling=%d settle_timeouts=%d", robot, core.hf_used,
                      core.hf_dropped_old, core.hf_dropped_bad, core.fl_dropped, core.jumps, core.hf_before_init,
                      core.restarts, core.hf_settling, core.settle_timeouts)

    rospy.Subscriber(rospy.get_param("~hf_topic", "/%s/lio_core/hf/opt_odometry_world_imu" % robot), Odometry, on_hf,
                     queue_size=50)
    if init_topic:
        def on_init(m):
            if core.ready_ns is None:
                core.set_ready(m.header.stamp.to_nsec())
                rospy.loginfo("hf_odom_fuser %s: HF initialised (first state on %s at t=%.3f)", robot, init_topic,
                              m.header.stamp.to_sec())
        rospy.Subscriber(init_topic, Odometry, on_init, queue_size=5)
    rospy.Subscriber(rospy.get_param("~fastlio_topic", "/%s/lio_core/odometry_fl" % robot), Odometry, on_fastlio,
                     queue_size=50)
    if core.level:
        from geometry_msgs.msg import Vector3Stamped
        rospy.Subscriber(rospy.get_param("~gravity_topic", "/%s/fastlio/gravity" % robot), Vector3Stamped,
                         lambda g: core.set_gravity((g.vector.x, g.vector.y, g.vector.z)), queue_size=5)
    rospy.Timer(rospy.Duration(30.0), report)
    rospy.spin()


if __name__ == "__main__":
    main()
