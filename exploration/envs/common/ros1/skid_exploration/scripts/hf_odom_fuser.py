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
(opt_, the method gate addendum I/J evaluated; hf_relay subscribed est_, which addendum I measured at 2.9-3.1 m ATE);
SKID_HF_OUTPUT=est selects est_.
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


def _finite_pose(position, quaternion_xyzw):
    p = np.asarray(position, dtype=float)
    q = np.asarray(quaternion_xyzw, dtype=float)
    return (p.shape == (3,) and q.shape == (4,) and np.all(np.isfinite(p)) and np.all(np.isfinite(q))
            and abs(np.linalg.norm(q) - 1) < 0.01)


class HfFuser:
    """FAST-LIO poses (scan stamps) + HF real-time smoother poses (state stamps) -> HF-corrected poses at scan stamps."""

    def __init__(self, history_s=10.0, jump_m=1.0, jump_rad=0.2, require_init=False, restart_gap_s=0.0):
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
        if self.A is None:
            self.A = T_C_B @ inv_T(T_W_I)
        elif self.reanchor:
            self.A = self.corr @ T_C_B @ inv_T(T_W_I)
        self.reanchor = False
        corr = self.A @ T_W_I @ inv_T(T_C_B)
        d = inv_T(self.corr) @ corr
        if np.linalg.norm(d[:3, 3]) > self.jump_m or rot_angle(d[:3, :3]) > self.jump_rad:
            self.jumps += 1
        self.corr = corr
        self.corr_stamp_ns = t_ns
        self.hf_used += 1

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
                   restart_gap_s=rospy.get_param("~restart_gap_s", 0.0))   # SKID_HF_RESPAWN
    pub = rospy.Publisher(rospy.get_param("~output_topic", "/%s/lio_core/odometry" % robot), Odometry, queue_size=20)
    cpub = rospy.Publisher(rospy.get_param("~correction_topic", "/%s/lio_core/hf/correction" % robot), PoseStamped,
                           queue_size=5)
    state = {"jumps": 0, "warned_wait": False, "restarts": 0}

    def on_hf(m):
        p = m.pose.pose.position
        q = m.pose.pose.orientation
        first = core.A is None
        core.add_hf(m.header.stamp.to_nsec(), (p.x, p.y, p.z), (q.x, q.y, q.z, q.w))
        if core.restarts != state["restarts"]:
            state["restarts"] = core.restarts
            rospy.logwarn("hf_odom_fuser %s: HF restarted at t=%.3f (%d so far): holding the correction, re-anchoring at "
                          "HF's next state", robot, m.header.stamp.to_sec(), core.restarts)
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
        if age is None:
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
                      "hf_before_init=%d hf_restarts=%d", robot, core.hf_used, core.hf_dropped_old, core.hf_dropped_bad,
                      core.fl_dropped, core.jumps, core.hf_before_init, core.restarts)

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
    rospy.Timer(rospy.Duration(30.0), report)
    rospy.spin()


if __name__ == "__main__":
    main()
