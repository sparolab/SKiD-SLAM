#!/usr/bin/env python3
"""BIEVR-LIO (SKID_R2_LIO_BACKEND=bievr) <-> the streams every odometry backend shares with the lio_odom_adapter.

Scan side (in):
    points_topic        the gated cloud /<robot>/fastlio/points (fastlio_cloud_filter: x y z intensity, one Gazebo ray
                        scan = one simulated instant, no per-point time).
    timed_points_topic  the same points and header with a float32 field `time` = 0 appended. BIEVR-LIO skips a cloud
                        without a per-point time field (t / time / timestamp); zero offsets are the true times here.
Pose side (out):
    input_topic         nav_msgs/Odometry of BIEVR-LIO's process_topics, one per scan it has registered: the pose of
                        the IMU (= the level LiDAR/IMU reference <robot>/velodyne) in BIEVR-LIO's own world. That
                        world is gravity-aligned and the first pose carries the start attitude, unlike FAST-LIO's
                        camera_init (= the first IMU frame, first pose identity).
    output_topic        /<robot>/lio_core/odometry, camera_init -> body: the pose relative to the first pose
                        (T_0^-1 T_k), stamped with the gated scan it belongs to. Only a pose whose stamp is one
                        relayed scan's stamp (within stamp_snap_s) goes out, each scan once, in stamp order: one pose
                        per gated scan with the scan's stamp, as FAST-LIO gives. The lio_odom_adapter's gravity (mean
                        of the first gated still IMU samples, in the first IMU frame) and everything after it stay as
                        for FAST-LIO.
Start check (the reason this node is `required`). BIEVR-LIO takes its biases and start attitude from the first
imu.t_init seconds (0.2 s) of the gated IMU, which fastlio_cloud_filter opens only after the spawner reports the
robot ready (the ANYmal: standing under tbai), 3 s of settling and 1 s of measured stillness. At the first pose
(stamp t0) the gated IMU over [t0 - window_s, t0] must span at least 0.9 window_s, be still (gyro standard deviation
of the worst axis, |mean acc| near gravity, acc standard deviation below a loose bound: the standing simulated ANYmal
shows up to 0.75 m/s^2 of 100 Hz accelerometer chatter with a quiet gyro) and agree with the first pose's attitude
(angle between the mean specific force and the pose's up direction). Then:
    EVENT bievr_init_ok ...             (INFO) and the relay starts.
Otherwise, nothing is published and the process exits with code 3; as a required node that ends the run:
    EVENT bievr_init_not_standstill ... (FATAL) the check failed (reason: short_imu_window | moving | gravity_mismatch)
    EVENT bievr_init_timeout ...        (FATAL) no pose although the gated scans have run init_timeout_s past the
                                        first one (BIEVR-LIO did not initialise: not running, no IMU, clouds refused).
The check waits until the IMU stream has reached t0 (the streams arrive on separate connections).
After the start, EVENT bievr_pose_gap (WARN, throttled) reports gated scans that got no pose for pose_gap_scans scans.
The ROS-free part (BievrRelay, timed_cloud) is unit-tested in test/test_bievr_odom_relay.py.
"""
import sys
import threading
from collections import deque

import numpy as np
from scipy.spatial.transform import Rotation as Rot

NS = 1000000000
FLOAT32 = 7   # sensor_msgs/PointField.FLOAT32


def timed_cloud(fields, point_step, data, time_field="time"):
    """Append a float32 zero field to a packed cloud.

    fields: [(name, offset, datatype, count)], data: bytes of n * point_step. Returns (fields, point_step, bytes), or
    None when the cloud already has a per-point time field BIEVR-LIO reads (it is then passed on as it is)."""
    if any(f[0] in ("t", "time", "timestamp") for f in fields):
        return None
    if point_step <= 0 or len(data) % point_step:
        raise ValueError("cloud data of %d bytes is not a multiple of point_step %d" % (len(data), point_step))
    n = len(data) // point_step
    out = np.zeros((n, point_step + 4), dtype=np.uint8)
    out[:, :point_step] = np.frombuffer(data, dtype=np.uint8).reshape(n, point_step)
    return list(fields) + [(time_field, point_step, FLOAT32, 1)], point_step + 4, out.tobytes()


class BievrRelay:
    """Start check on the IMU window before the first pose, then poses relative to the first pose on scan stamps."""

    def __init__(self, window_s=0.2, gyro_std=0.05, acc_std=1.5, acc_norm_tol=0.3, gravity=9.8,
                 max_gravity_mismatch_deg=1.0, imu_wait_s=0.5, init_timeout_s=5.0, stamp_snap_s=1e-3,
                 scan_history=400):
        self.window_ns = int(round(window_s * NS))
        self.gyro_std = float(gyro_std)
        self.acc_std = float(acc_std)
        self.acc_norm_tol = float(acc_norm_tol)
        self.gravity = float(gravity)
        self.max_mismatch = float(max_gravity_mismatch_deg)   # <= 0: not checked
        self.imu_wait_ns = int(round(imu_wait_s * NS))
        self.init_timeout_ns = int(round(init_timeout_s * NS))
        self.snap_ns = int(round(stamp_snap_s * NS))
        self.imu = deque()                        # (stamp_ns, gyr(3), acc(3)) until the start check
        self.scans = deque(maxlen=scan_history)   # stamps of the relayed scans that have no pose yet
        self.pending = []                         # poses held until the IMU reaches the first pose's stamp
        self.state = "waiting"                    # waiting | ok | failed
        self.check = None                         # dict of the start check (see _start_check)
        self.R0_inv = None
        self.P0 = None
        self.last_ns = None                       # stamp of the last output pose
        self.first_scan_ns = None
        self.newest_scan_ns = None
        self.counts = {"scans": 0, "poses_in": 0, "poses_out": 0, "unmatched": 0, "out_of_order": 0,
                       "scans_without_pose": 0}

    # ---------------------------------------------------------------------------------------------- inputs
    def add_scan(self, stamp_ns):
        """One relayed gated scan. Returns False once the start has failed (init timeout), else True."""
        t = int(stamp_ns)
        if self.newest_scan_ns is not None and t <= self.newest_scan_ns:
            return self.state != "failed"
        if len(self.scans) == self.scans.maxlen:
            self.counts["scans_without_pose"] += 1
        self.scans.append(t)
        self.newest_scan_ns = t
        self.counts["scans"] += 1
        if self.first_scan_ns is None:
            self.first_scan_ns = t
        if self.state == "waiting" and not self.pending and t - self.first_scan_ns > self.init_timeout_ns:
            self.state = "failed"
            self.check = {"ok": False, "reason": "no_pose", "t0": self.first_scan_ns * 1e-9,
                          "waited": (t - self.first_scan_ns) * 1e-9, "scans": self.counts["scans"]}
        return self.state != "failed"

    def add_imu(self, stamp_ns, gyr, acc):
        """One gated IMU sample. Returns the list of output poses released by it (start check passed), else []."""
        if self.state != "waiting":
            return []
        g = np.asarray(gyr, dtype=float)
        a = np.asarray(acc, dtype=float)
        if g.shape == (3,) and a.shape == (3,) and np.all(np.isfinite(g)) and np.all(np.isfinite(a)):
            self.imu.append((int(stamp_ns), g, a))
            keep_from = int(stamp_ns) - 4 * self.window_ns - NS
            while self.imu and self.imu[0][0] < keep_from and not self.pending:
                self.imu.popleft()
        return self._try_start()

    def add_pose(self, stamp_ns, position, quaternion_xyzw):
        """One BIEVR-LIO pose. Returns the list of output poses (stamp_ns, position, quaternion xyzw): empty while the
        start check waits for the IMU or after it failed (self.state == 'failed', self.check says why)."""
        P = np.asarray(position, dtype=float)
        Q = np.asarray(quaternion_xyzw, dtype=float)
        if not (P.shape == (3,) and Q.shape == (4,) and np.all(np.isfinite(P)) and np.all(np.isfinite(Q))
                and abs(np.linalg.norm(Q) - 1) < 0.01):
            return []
        self.counts["poses_in"] += 1
        if self.state == "failed":
            return []
        if self.state == "waiting":
            self.pending.append((int(stamp_ns), P, Q))
            return self._try_start()
        return self._relative(int(stamp_ns), P, Q)

    def scans_waiting(self):
        """Relayed scans older than the newest one that have no pose yet (after the start)."""
        return max(0, len(self.scans) - 1) if self.state == "ok" else 0

    # ---------------------------------------------------------------------------------------------- start
    def _try_start(self):
        if self.state != "waiting" or not self.pending:
            return []
        t0 = self.pending[0][0]
        newest_imu = self.imu[-1][0] if self.imu else None
        newest_pose = self.pending[-1][0]
        # wait until the IMU has reached t0; give up waiting once the poses have run imu_wait_s past it
        if (newest_imu is None or newest_imu < t0) and newest_pose - t0 < self.imu_wait_ns:
            return []
        _, P0, Q0 = self.pending[0]
        R0 = Rot.from_quat(Q0)
        self.check = self._start_check(t0, R0)
        if not self.check["ok"]:
            self.state = "failed"
            self.pending = []
            return []
        self.state = "ok"
        self.R0_inv = R0.inv()
        self.P0 = P0
        self.imu.clear()
        out = []
        for t, P, Q in self.pending:
            out += self._relative(t, P, Q)
        self.pending = []
        return out

    def _start_check(self, t0, R0):
        w = [s for s in self.imu if t0 - self.window_ns <= s[0] <= t0]
        c = {"t0": t0 * 1e-9, "n": len(w), "span": 0.0, "gyro_std": float("nan"), "acc_std": float("nan"),
             "acc_norm": float("nan"), "tilt_deg": float("nan"), "mismatch_deg": float("nan"), "ok": False,
             "reason": "short_imu_window"}
        if len(w) < 2:
            return c
        g = np.array([s[1] for s in w])
        a = np.array([s[2] for s in w])
        am = a.mean(0)
        c["span"] = (w[-1][0] - w[0][0]) * 1e-9
        c["gyro_std"] = float(g.std(0).max())
        c["acc_std"] = float(a.std(0).max())
        c["acc_norm"] = float(np.linalg.norm(am))
        if c["acc_norm"] > 1e-6:
            up_imu = am / c["acc_norm"]                      # up in the IMU frame at rest
            up_pose = R0.inv().apply([0.0, 0.0, 1.0])        # up of BIEVR-LIO's world, in the first IMU frame
            c["tilt_deg"] = float(np.degrees(np.arccos(np.clip(up_imu[2], -1.0, 1.0))))
            c["mismatch_deg"] = float(np.degrees(np.arccos(np.clip(up_imu @ up_pose, -1.0, 1.0))))
        if c["span"] < 0.9 * self.window_ns * 1e-9:
            c["reason"] = "short_imu_window"
        elif not (c["gyro_std"] < self.gyro_std and c["acc_std"] < self.acc_std
                  and abs(c["acc_norm"] - self.gravity) < self.acc_norm_tol):
            c["reason"] = "moving"
        elif self.max_mismatch > 0 and not c["mismatch_deg"] <= self.max_mismatch:
            c["reason"] = "gravity_mismatch"
        else:
            c["reason"] = ""
            c["ok"] = True
        return c

    def _relative(self, t, P, Q):
        # the gated scan this pose belongs to: older scans without a pose are counted and dropped
        scan = None
        while self.scans and self.scans[0] < t - self.snap_ns:
            self.scans.popleft()
            self.counts["scans_without_pose"] += 1
        if self.scans and abs(self.scans[0] - t) <= self.snap_ns:
            scan = self.scans.popleft()
        if scan is None:
            self.counts["unmatched"] += 1
            return []
        if self.last_ns is not None and scan <= self.last_ns:
            self.counts["out_of_order"] += 1
            return []
        self.last_ns = scan
        self.counts["poses_out"] += 1
        R = self.R0_inv * Rot.from_quat(Q)
        return [(scan, self.R0_inv.apply(P - self.P0), R.as_quat())]


def describe(c):
    if c.get("reason") == "no_pose":
        return ("no pose from BIEVR-LIO %.1f s (%d gated scans) after the first gated scan at t=%.3f"
                % (c["waited"], c["scans"], c["t0"]))
    return ("t=%.3f: IMU window %.2f s (%d samples), gyro std %.5f rad/s, acc std %.4f m/s^2, |acc| %.3f m/s^2, "
            "initial tilt %.2f deg, gravity mismatch %.3f deg" % (c["t0"], c["span"], c["n"], c["gyro_std"],
                                                                  c["acc_std"], c["acc_norm"], c["tilt_deg"],
                                                                  c["mismatch_deg"]))


def main():
    import rospy
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Imu, PointCloud2, PointField

    rospy.init_node("bievr_odom_relay")
    robot = rospy.get_param("~robot")
    core = BievrRelay(rospy.get_param("~window_s", 0.2), rospy.get_param("~standstill_gyro_std", 0.05),
                      rospy.get_param("~standstill_acc_std", 1.5), rospy.get_param("~standstill_acc_norm_tol", 0.3),
                      rospy.get_param("~gravity", 9.8), rospy.get_param("~max_gravity_mismatch_deg", 1.0),
                      init_timeout_s=rospy.get_param("~init_timeout_s", 5.0),
                      stamp_snap_s=rospy.get_param("~stamp_snap_s", 1e-3))
    gap_scans = int(rospy.get_param("~pose_gap_scans", 20))
    pub = rospy.Publisher(rospy.get_param("~output_topic", "/%s/lio_core/odometry" % robot), Odometry, queue_size=50)
    cloud_pub = rospy.Publisher(rospy.get_param("~timed_points_topic", "/%s/lio_core/points_timed" % robot),
                                PointCloud2, queue_size=50)
    state = {"reported": False, "exit": 0}
    subs = {}
    lock = threading.Lock()   # the subscribers call back on their own threads

    def fail(event, text):
        rospy.logfatal("bievr_odom_relay %s: EVENT %s %s; ending the run.", robot, event, text)
        sys.stdout.flush()
        sys.stderr.flush()
        state["exit"] = 3
        rospy.signal_shutdown(event)

    def publish(poses):
        if core.state != "waiting" and not state["reported"]:
            state["reported"] = True
            subs["imu"].unregister()
            if core.state == "ok":
                rospy.loginfo("bievr_odom_relay %s: EVENT bievr_init_ok at %s", robot, describe(core.check))
                sys.stdout.flush()   # a piped stdout is block-buffered: the line would reach launch.log only at exit
            elif core.check["reason"] == "no_pose":
                fail("bievr_init_timeout", "(%s)" % describe(core.check))
                return
            else:
                fail("bievr_init_not_standstill", "(%s) at %s. BIEVR-LIO takes its biases and start attitude from "
                     "this window" % (core.check["reason"], describe(core.check)))
                return
        for t, P, Q in poses:
            o = Odometry()
            o.header.stamp = rospy.Time(t // NS, t % NS)
            o.header.frame_id = "camera_init"
            o.child_frame_id = "body"
            o.pose.pose.position.x, o.pose.pose.position.y, o.pose.pose.position.z = P
            (o.pose.pose.orientation.x, o.pose.pose.orientation.y, o.pose.pose.orientation.z,
             o.pose.pose.orientation.w) = Q
            pub.publish(o)

    def on_cloud(m):
        timed = timed_cloud([(f.name, f.offset, f.datatype, f.count) for f in m.fields], m.point_step, m.data)
        if timed is not None:
            fields, step, data = timed
            m.fields = [PointField(*f) for f in fields]
            m.point_step, m.row_step, m.data = step, step * m.width, data
        with lock:
            alive = core.add_scan(m.header.stamp.to_nsec())
            if not alive:
                publish([])
                return
            waiting = core.scans_waiting()
        cloud_pub.publish(m)
        if waiting >= gap_scans:
            rospy.logwarn_throttle(10.0, "bievr_odom_relay %s: EVENT bievr_pose_gap %d gated scans without a pose "
                                   "(counts %s)" % (robot, waiting, core.counts))

    def on_imu(m):
        g, a = m.angular_velocity, m.linear_acceleration
        with lock:
            publish(core.add_imu(m.header.stamp.to_nsec(), (g.x, g.y, g.z), (a.x, a.y, a.z)))

    def on_odom(m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        with lock:
            publish(core.add_pose(m.header.stamp.to_nsec(), (p.x, p.y, p.z), (q.x, q.y, q.z, q.w)))

    subs["imu"] = rospy.Subscriber(rospy.get_param("~imu_topic", "/%s/fastlio/imu" % robot), Imu, on_imu,
                                   queue_size=2000)
    rospy.Subscriber(rospy.get_param("~input_topic", "/%s/lio_core/bievr_lio/odom" % robot), Odometry, on_odom,
                     queue_size=100)
    rospy.Subscriber(rospy.get_param("~points_topic", "/%s/fastlio/points" % robot), PointCloud2, on_cloud,
                     queue_size=50, buff_size=1 << 26)
    rospy.on_shutdown(lambda: rospy.loginfo("bievr_odom_relay %s: %s", robot, core.counts))
    rospy.spin()
    sys.exit(state["exit"])


if __name__ == "__main__":
    main()
