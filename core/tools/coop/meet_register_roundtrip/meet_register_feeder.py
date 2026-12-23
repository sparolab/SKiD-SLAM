#!/usr/bin/env python3
"""meet_register_feeder.py PAY_DIR LOG_DIR [case=both|b_merge_off]      (robots: robot1, robot2; robot3 has no nodes)

Drives roundtrip.launch (two robots' real coop_node + skid_merge + worker, no simulator):
  keyframe node   each robot's recorded keyframes (PAY_DIR/<robot>.pay, kf2payload of a run's kfdump) as
                  commergepp/uplink + commergepp/descriptors_out, re-stamped with the clock; its scans on skid/scan_req
  link relay      /<x>/skid/out/<name> -> /<y>/skid/link/<x>/<name>, ideal
  planners        gbplanner/odometry, gbplanner/coop/mate, skid/link/<mate>/coop_self from a scripted track
Script: feed until both merge states hold both robots (the join) -> the pair apart (100 m) -> a moves 10 m, b comes
to 12 m and both stand (meeting 1 of a and of b) -> wait for each robot's fusion_complete of that meeting ->
(case both) c, a robot without keyframes, comes within range of a after a moved 10 m more (meeting 2 of a: the
worker cannot try). Then the logs are checked; exit code 0 = every check passed."""
import json, os, struct, sys, time
import numpy as np
import rospy
from geometry_msgs.msg import Pose
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2, PointField
from skid_msgs.msg import CommergeDescriptor, CommergeMapMergeState, CommergeScanRequest, CommergeScanResponse
from std_msgs.msg import UInt8MultiArray

pay_dir, log_dir = sys.argv[1], sys.argv[2]
A, B, C = "robot1", "robot2", "robot3"
case = sys.argv[3] if len(sys.argv) > 3 else "both"
TIMEOUT = float(os.environ.get("MEET_TIMEOUT_S", "60"))


def pay(path):
    out, f = [], open(path, "rb")
    while True:
        h = f.read(148)
        if len(h) < 148:
            break
        kid, stamp = struct.unpack_from("<Qd", h)
        T = np.array(struct.unpack_from("<16d", h, 16)).reshape(4, 4)
        n = struct.unpack_from("<I", h, 144)[0]
        p = f.read(n)
        N = struct.unpack("<I", f.read(4))[0]
        pts = np.frombuffer(f.read(12 * N), "<f4").reshape(N, 3).copy()
        out.append((kid, stamp, T, p, pts))
    return out


def quat(T):
    from tf.transformations import quaternion_from_matrix
    M = np.eye(4)
    M[:3, :3] = T[:3, :3]
    return list(quaternion_from_matrix(M))


rospy.init_node("meet_register_feeder")
K = {r: pay(os.path.join(pay_dir, r + ".pay")) for r in (A, B)}
scans = {r: {k[0]: k[4] for k in K[r]} for r in K}
t_origin = rospy.Time.now()
pub_up = {r: rospy.Publisher("/%s/commergepp/uplink" % r, UInt8MultiArray, queue_size=400) for r in K}
pub_de = {r: rospy.Publisher("/%s/commergepp/descriptors_out" % r, CommergeDescriptor, queue_size=400) for r in K}
pub_sc = {r: rospy.Publisher("/%s/skid/scan_resp" % r, CommergeScanResponse, queue_size=50) for r in K}
desc = {r: {} for r in K}
count = dict(scan_req=0, relayed=0)


def answer(q, r):
    count["scan_req"] += 1
    k = q.target_keyframe_id
    d = desc[r].get(k)
    m = CommergeScanResponse()
    m.header.stamp = rospy.Time.now()
    m.request_id, m.robot_id, m.keyframe_id = q.request_id, r, k
    pts = scans[r].get(k)
    m.available = d is not None and pts is not None
    if m.available:
        m.pose_reference_mode, m.origin_epoch, m.origin_source_stamp = d.pose_reference_mode, d.origin_epoch, d.origin_source_stamp
        m.source_stamp, m.local_map_frame, m.sensor_frame, m.local_sensor_pose = d.source_stamp, d.local_map_frame, d.sensor_frame, d.local_sensor_pose
        c = PointCloud2()
        c.header.frame_id = d.sensor_frame
        c.height, c.width = 1, len(pts)
        c.fields = [PointField(n, 4 * i, PointField.FLOAT32, 1) for i, n in enumerate("xyz")]
        c.point_step, c.row_step, c.is_dense = 12, 12 * len(pts), True
        c.data = pts.astype("<f4").tobytes()
        m.cloud, m.point_count, m.serialized_bytes = c, len(pts), 12 * len(pts)
    else:
        m.failure_reason = "unknown keyframe"
    pub_sc[r].publish(m)


for r in K:
    rospy.Subscriber("/%s/skid/scan_req" % r, CommergeScanRequest, answer, callback_args=r, queue_size=50)

# the link: ideal
for x, y in ((A, B), (B, A)):
    for name in ("keyframe", "transform", "scan_req_to_" + y, "scan_resp_to_" + y, "meet_state", "kf_pose_to_" + y,
                 "kf_pose_ack_to_" + y):
        p = rospy.Publisher("/%s/skid/link/%s/%s" % (y, x, name), UInt8MultiArray, queue_size=400)

        def relay(m, p=p):
            count["relayed"] += 1
            p.publish(m)
        rospy.Subscriber("/%s/skid/out/%s" % (x, name), UInt8MultiArray, relay, queue_size=400)

state = {}
for r in K:
    rospy.Subscriber("/%s/skid/map_merge/state" % r, CommergeMapMergeState,
                     lambda m, r=r: state.__setitem__(r, (list(m.aligned_robots), m.accepted_alignment_count)), queue_size=5)

# the planners' poses: one world, every robot's frame = the world (the coordinator only needs distances)
pos = {A: [0.0, 0.0], B: [100.0, 0.0], C: None}
pub_od = {r: rospy.Publisher("/%s/gbplanner/odometry" % r, Odometry, queue_size=20) for r in K}
pub_mate = {r: rospy.Publisher("/%s/gbplanner/coop/mate" % r, Odometry, queue_size=20) for r in K}
pub_self = {(r, m): rospy.Publisher("/%s/skid/link/%s/coop_self" % (r, m), Odometry, queue_size=20) for r in K for m in (A, B, C) if m != r}


def odom(p, frame, child):
    m = Odometry()
    m.header.stamp, m.header.frame_id, m.child_frame_id = rospy.Time.now(), frame, child
    m.pose.pose.position.x, m.pose.pose.position.y = p
    m.pose.pose.orientation.w = 1.0
    return m


def poses(_=None):
    for r in K:
        pub_od[r].publish(odom(pos[r], r + "/map", r + "/base_link"))
        for m in (A, B, C):
            if m != r and pos[m] is not None and (m != C or r == A):      # c is only ever seen by a
                pub_mate[r].publish(odom(pos[m], r + "/map", m + "/base_link"))
                pub_self[(r, m)].publish(odom(pos[m], m + "/map", m + "/base_link"))


rospy.Timer(rospy.Duration(0.5), poses)


def events(r):
    f = os.path.join(log_dir, "coop_cbba_%s.jsonl" % r)
    return [json.loads(l) for l in open(f)] if os.path.exists(f) else []


def wait(what, ok, limit):
    t0 = time.time()
    while not rospy.is_shutdown() and time.time() - t0 < limit:
        if ok():
            print("ok   %-58s after %5.1f s" % (what, time.time() - t0), flush=True)
            return True
        time.sleep(0.5)
    print("FAIL %-58s not within %.0f s" % (what, limit), flush=True)
    return False


fails = []


def check(what, cond, more=""):
    print("%s %s %s" % ("ok  " if cond else "FAIL", what, more), flush=True)
    if not cond:
        fails.append(what)


time.sleep(3.0)
# ---- 1 the join: the recorded keyframes, both robots interleaved by their recorded stamps
feed = sorted([(k[1], r, k) for r in K for k in K[r]], key=lambda x: x[0])
joined = lambda: all(len(state.get(r, ([], 0))[0]) >= 2 and state[r][1] > 0 for r in K)
n = 0
for stamp, r, (kid, _, T, payload, pts) in feed:
    if rospy.is_shutdown() or joined():
        break
    d = CommergeDescriptor()
    d.header.stamp = d.source_stamp = rospy.Time.now()
    d.header.frame_id = d.local_map_frame = r + "/map"
    d.robot_id, d.pose_reference_mode, d.origin_epoch, d.origin_source_stamp = r, "local_origin", 1, t_origin
    d.keyframe_id, d.sensor_frame, d.point_count, d.descriptor_backend = kid, r + "/sensor", len(pts), "inlier"
    d.local_sensor_pose = Pose()
    d.local_sensor_pose.position.x, d.local_sensor_pose.position.y, d.local_sensor_pose.position.z = T[:3, 3]
    q = quat(T)
    d.local_sensor_pose.orientation.x, d.local_sensor_pose.orientation.y, d.local_sensor_pose.orientation.z, d.local_sensor_pose.orientation.w = q
    desc[r][kid] = d
    pub_de[r].publish(d)
    pub_up[r].publish(UInt8MultiArray(data=payload))
    n += 1
    time.sleep(0.3)
print("fed %d of %d keyframes, relayed %d link messages, %d own scan requests" % (n, len(feed), count["relayed"], count["scan_req"]), flush=True)
if not wait("both merge states hold both robots (the join)", joined, 120):
    print("states:", state, flush=True)
    sys.exit(2)
wait("both coop nodes saw the join (meeting_fusion_complete)", lambda: all(any(e["event"] == "meeting_fusion_complete" for e in events(r)) for r in K), 30)
# the join's own auction (fusion gate: 30 s at most) must be over before a meeting may open
time.sleep(40.0)

# ---- 2 meeting 1: apart, then a moved 10 m and b at 12 m from it, both standing
pos[A], pos[B] = [10.0, 0.0], [22.0, 0.0]
of = lambda r, name, **kw: [e for e in events(r) if e["event"] == name and all(e["data"].get(k) == v for k, v in kw.items())]
wait("meeting 1 opens on both robots", lambda: all(of(r, "mate_meeting_open", meeting=1) for r in K), 30)
wait("each robot asks its merge node once", lambda: all(of(r, "mate_register_request", meeting=1) for r in K), 30)
wait("each robot's meeting 1 closes with its one fusion_complete",
     lambda: all(of(r, "mate_meeting_closed", meeting=1) and of(r, "meeting_fusion_complete", meeting=1) for r in K), TIMEOUT + 30)
for r in K:
    ev = [e for e in events(r) if e["data"].get("meeting") == 1 or e["event"] == "mate_proximity_enter"]
    names = [e["event"] for e in ev if e["event"] != "mate_proximity_enter" or e["data"].get("armed")]
    check("%s: order enter, open, request, closed, fusion_complete" % r,
          names == ["mate_proximity_enter", "mate_meeting_open", "mate_register_request", "mate_meeting_closed", "meeting_fusion_complete"], str(names))
    c = (of(r, "mate_meeting_closed", meeting=1) or [dict(data={})])[0]["data"]
    print("     %s mate_meeting_closed: %s" % (r, json.dumps(c)), flush=True)
    merge = [json.loads(l) for l in open(os.path.join(log_dir, "skid_merge", "events_%s.jsonl" % r)) if '"meet_' in l]
    done = [e for e in merge if e["event"] == "meet_proximity"]
    reg = [e for e in merge if e["event"] == "meet_registered"]
    if r == B and case == "b_merge_off":
        check("%s: no report (its merge node has the switch off) -> closed by the timeout" % r,
              c.get("timeout") is True and c.get("answers") == 0 and not done and not reg, "worker events %d" % len(done))
        check("%s: closed %.0f s after the opening" % (r, TIMEOUT), abs(c.get("stage_s", {}).get("total", -1) - TIMEOUT) <= 1.0)
    else:
        check("%s: the worker ran the episode (meet_proximity done) and the merge node reported it" % r,
              len(done) == 1 and done[0].get("result") == "done" and len(reg) == 1, json.dumps(done[:1])[:400])
        check("%s: the record counts the answer, no timeout" % r, c.get("timeout") is False and c.get("answers") == 1 and c.get("requests") == 1)
        if reg:
            print("     %s meet_registered: %s" % (r, json.dumps({k: reg[0].get(k) for k in (
                "registrations", "passed_fit", "passed_dense", "added", "path", "crosses", "pcm_updated", "frame_updates",
                "transform_change_m", "transform_change_deg", "seconds", "register_ms", "total_ms")})), flush=True)
            check("%s: the record's numbers are the merge node's" % r,
                  c.get("hypotheses_added") == reg[0].get("added") and c.get("passed_fit") == reg[0].get("passed_fit")
                  and c.get("registered") == (reg[0].get("added", 0) > 0))
    check("%s: exactly one fusion_complete for the meeting" % r, len(of(r, "meeting_fusion_complete", meeting=1)) == 1)

# ---- 3 the worker cannot try: robot c (no keyframes anywhere) comes within range of a
if case == "both":
    time.sleep(40.0)                         # meeting 1's auction (fusion gate) over
    pos[C] = [130.0, 0.0]
    time.sleep(4.0)
    pos[A], pos[C] = [20.0, 0.0], [32.0, 0.0]
    wait("meeting 2 of %s (with %s) closes" % (A, C), lambda: bool(of(A, "meeting_fusion_complete", meeting=2)), TIMEOUT + 40)
    c = (of(A, "mate_meeting_closed", meeting=2) or [dict(data={})])[0]["data"]
    print("     %s mate_meeting_closed: %s" % (A, json.dumps(c)), flush=True)
    per = (c.get("per_mate") or [{}])[0]
    check("%s: the worker could not try (few keyframes), reported at once, the meeting still auctions" % A,
          per.get("mate") == C and per.get("attempted") is False and per.get("reason") == "few_keyframes"
          and c.get("registered") is False and c.get("timeout") is False)
    check("%s saw no second meeting" % B, not of(B, "mate_meeting_open", meeting=2))
print("RESULT %s: %s" % (case, "all checks passed" if not fails else "FAILED: " + "; ".join(fails)), flush=True)
sys.exit(1 if fails else 0)
