#!/usr/bin/env python3
"""MUI-TARE (re-implemented), the merge stage on the team's server (RA-L Sec. IV-A/B, Alg. 1; ActiveMerge): one node
in the run, on the robot that carries the server. What it does and what is ours: src/skid_muitare/merge/stage.py.

In:  the keyframes every robot's merge node broadcasts (pose in the robot's map, R-SOLiD), the scans it asks them
     for, and the robots' positions (skid_muitare/AgentState). Names: src/skid_muitare/agent.py.
     Its own robot's scans come from that robot's keyframe node (~own_scan_request / ~own_scan_response, with the
     identity fields of ~own_descriptors).
Out: ~merge (geometry_msgs/TransformStamped: header.frame_id = robot a, child_frame_id = robot b, p_a = T p_b), given
     once per merged pair and repeated every ~repeat_s for a late listener;
     skid_muitare/ActiveMerge to the robot ActiveMerge drives, once per cycle.
Registration: this environment's own program and checks (skid_kiss_register --dense).
Log: <log_dir>/muitare_merge.jsonl (selections with L, distance and w; registrations; ActiveMerge's events).
"""
import json
import os
import queue
import sys
import threading

import numpy as np
import roslib.packages
import rospy
from geometry_msgs.msg import Point32, TransformStamped
from sensor_msgs import point_cloud2
from std_msgs.msg import UInt8MultiArray

from skid_msgs.msg import CommergeDescriptor, CommergeScanRequest, CommergeScanResponse
from skid_muitare import agent
from skid_muitare.merge import wire
from skid_muitare.merge.register import Register
from skid_muitare.msg import ActiveMerge, AgentState

LINK_VOXEL_M = 0.5            # the robots' merge nodes thin a scan to this before it crosses the link
OWN_REQUEST_BASE = 1 << 40    # request numbers of this node to its own robot's keyframe node: far from the merge node's


def quaternion(R):
    w = np.sqrt(max(0.0, 1.0 + R[0, 0] + R[1, 1] + R[2, 2])) / 2.0
    x = np.sqrt(max(0.0, 1.0 + R[0, 0] - R[1, 1] - R[2, 2])) / 2.0
    y = np.sqrt(max(0.0, 1.0 - R[0, 0] + R[1, 1] - R[2, 2])) / 2.0
    z = np.sqrt(max(0.0, 1.0 - R[0, 0] - R[1, 1] + R[2, 2])) / 2.0
    return np.copysign(x, R[2, 1] - R[1, 2]), np.copysign(y, R[0, 2] - R[2, 0]), np.copysign(z, R[1, 0] - R[0, 1]), w


class Node:
    def __init__(self):
        self.robots = [r for r in str(rospy.get_param('~team')).split(',') if r]
        self.server, self.link = rospy.get_param('~server'), rospy.get_param('~link')
        if len(self.robots) < 2 or self.server not in self.robots or self.link not in ('relay', 'ideal'):
            raise SystemExit('muitare_merge: ~team needs two robots at least, ~server one of them, ~link relay or ideal')
        # the sequence selection is Commerge's public AutoMerge-style baseline (setup_baselines.sh fetches it at a pin)
        sys.path.insert(0, rospy.get_param('~python_path'))
        from skid_muitare.merge.stage import Stage, voxel
        self.voxel = voxel
        program = rospy.get_param('~register', '') or (roslib.packages.find_node('skid_slam', 'skid_kiss_register') or [''])[0]
        if not program or not os.path.exists(program):
            raise SystemExit('muitare_merge: the registration program skid_kiss_register of skid_slam is not built')
        self.register = Register(program, str(rospy.get_param('~register_arguments', '')).split())
        self.lock = threading.Lock()
        self.stage = Stage(self.robots, period_s=float(rospy.get_param('~period_s', 5.0)),
                           scan_timeout_s=float(rospy.get_param('~scan_timeout_s', 15.0)))
        self.ready = queue.Queue()
        self.own, self.own_asked, self.next_own = {}, {}, OWN_REQUEST_BASE
        self.asked = {}                                   # (robot, keyframe) -> time asked
        self.sent = {}                                    # pair -> TransformStamped
        self.counts = {'keyframes': 0, 'not_keyframes': 0, 'scans_asked': 0, 'scans_here': 0, 'scans_missing': 0, 'link_scan_bytes': 0}
        log_dir = rospy.get_param('~log_dir', '')
        self.log = open(os.path.join(log_dir, 'muitare_merge.jsonl'), 'a', buffering=1) if log_dir else None
        self.merge_pub = rospy.Publisher('~merge', TransformStamped, queue_size=10)
        self.own_req = rospy.Publisher('~own_scan_request', CommergeScanRequest, queue_size=50)
        self.req, self.act = {}, {}
        for r in self.robots:
            rospy.Subscriber(agent.keyframe_topic(r, self.server, self.link), UInt8MultiArray, self.on_keyframe, callback_args=r, queue_size=400)
            rospy.Subscriber(agent.state_topic(r, self.server, self.link, True), AgentState, self.on_state, callback_args=r, queue_size=2)
            self.act[r] = rospy.Publisher(agent.active_topic(r, self.server, self.link, True), ActiveMerge, queue_size=2)
            if r != self.server:
                self.req[r] = rospy.Publisher(agent.scan_request_topic(r, self.server, self.link), UInt8MultiArray, queue_size=50)
                rospy.Subscriber(agent.scan_response_topic(r, self.server, self.link), UInt8MultiArray, self.on_scan, callback_args=r, queue_size=50)
        rospy.Subscriber('~own_descriptors', CommergeDescriptor, self.on_own_descriptor, queue_size=100)
        rospy.Subscriber('~own_scan_response', CommergeScanResponse, self.on_own_scan, queue_size=50)
        self.worker = threading.Thread(target=self.registrations, daemon=True)
        self.worker.start()
        rospy.on_shutdown(self.register.close)
        self.repeat_s, self.last_repeat = float(rospy.get_param('~repeat_s', 5.0)), 0.0
        rospy.Timer(rospy.Duration(float(rospy.get_param('~cycle_s', 1.0))), self.on_timer)
        rospy.loginfo('muitare_merge: team %s on %s, selection every %.1f s, registration %s' % (
            ','.join(self.robots), self.server, self.stage.period_s, program))

    def write(self, records):
        if self.log:
            for record in records:
                self.log.write(json.dumps(record, default=float) + '\n')

    # inputs
    def on_keyframe(self, msg, robot):
        try:
            k = wire.keyframe(msg.data)
        except wire.NotThisRecord:
            self.counts['not_keyframes'] += 1
            return
        if k['robot'] != robot:
            return
        with self.lock:
            self.counts['keyframes'] += 1
            self.stage.on_keyframe(robot, k['id'], k['T'], k['descriptor'])

    def on_state(self, msg, robot):
        if msg.robot == robot:
            with self.lock:
                self.stage.on_pose(robot, (msg.position.x, msg.position.y, msg.position.z))

    def on_scan(self, msg, robot):
        try:
            ident, points = wire.scan_response(msg.data)
        except wire.NotThisRecord:
            return
        with self.lock:
            if self.asked.pop((robot, ident), None) is None:
                return                                    # an answer to the robot's own merge node, not to this one
            self.counts['scans_here' if points is not None else 'scans_missing'] += 1
            self.counts['link_scan_bytes'] += len(msg.data)
            self.stage.on_scan(robot, ident, points)

    def on_own_descriptor(self, msg):
        if msg.robot_id == self.server:
            with self.lock:
                self.own[int(msg.keyframe_id)] = msg
                while len(self.own) > 2 * self.stage.selection.history_keyframes:
                    self.own.pop(next(iter(self.own)))

    def on_own_scan(self, msg):
        with self.lock:
            ident = self.own_asked.pop(int(msg.request_id), None)
        if ident is None or msg.robot_id != self.server:
            return
        points = None
        if msg.available:
            cloud = np.array(list(point_cloud2.read_points(msg.cloud, field_names=('x', 'y', 'z'), skip_nans=True)), dtype=float)
            points = self.voxel(cloud.reshape(-1, 3), LINK_VOXEL_M)
        with self.lock:
            self.asked.pop((self.server, ident), None)
            self.counts['scans_here' if points is not None else 'scans_missing'] += 1
            self.stage.on_scan(self.server, ident, points)

    # outputs
    def ask(self, robot, ident, now):
        if (robot, ident) in self.asked:
            return
        self.asked[(robot, ident)] = now
        self.counts['scans_asked'] += 1
        if robot != self.server:
            self.req[robot].publish(UInt8MultiArray(data=wire.scan_request(ident)))
            return
        d = self.own.get(ident)
        if d is None:                                     # its descriptor was not seen here: the scan cannot be named
            self.asked.pop((robot, ident))
            self.counts['scans_missing'] += 1
            self.stage.on_scan(robot, ident, None)
            return
        q = CommergeScanRequest()
        q.header.stamp, q.header.frame_id = rospy.Time.from_sec(now), d.local_map_frame
        q.request_id = self.next_own
        self.next_own += 1
        q.target_robot_id, q.target_keyframe_id, q.target_source_stamp = self.server, d.keyframe_id, d.source_stamp
        q.target_map_frame, q.target_sensor_frame = d.local_map_frame, d.sensor_frame
        q.target_origin_epoch, q.target_origin_source_stamp = d.origin_epoch, d.origin_source_stamp
        q.target_pose_reference_mode = d.pose_reference_mode
        self.own_asked[q.request_id] = ident
        self.own_req.publish(q)

    def on_timer(self, _event):
        now = rospy.get_time()
        with self.lock:
            for key in [k for k, t in self.asked.items() if now - t > self.stage.scan_timeout_s]:
                self.asked.pop(key)                       # the stage gives the scan up at the same time
            ask, ready = self.stage.step(now)
            for robot, ident in ask:
                self.ask(robot, ident, now)
            waypoints = self.stage.active(now)
            states = {m.agent: m.state.value for m in self.stage.coordinator.active.values()}
            records = self.stage.drain()
        for job in ready:
            self.ready.put(job)
        for robot in self.robots:
            word = ActiveMerge()
            word.header.stamp, word.robot = rospy.Time.from_sec(now), robot
            word.active = robot in waypoints
            if word.active:
                word.waypoint, word.state = Point32(*waypoints[robot]), states.get(robot, '')
            self.act[robot].publish(word)
        if now - self.last_repeat >= self.repeat_s:
            self.last_repeat = now
            for msg in self.sent.values():
                self.merge_pub.publish(msg)
            records.append(dict(self.counts, t=now, event='counts', register_calls=self.register.calls, register_failures=self.register.failures,
                                selections=self.stage.select_calls, select_s=round(self.stage.select_s, 3), select_max_s=round(self.stage.select_max_s, 3)))
        self.write(records)

    def registrations(self):
        while not rospy.is_shutdown():
            try:
                job = self.ready.get(timeout=0.5)
            except queue.Empty:
                continue
            started = rospy.get_time()
            enough = min(job['target_far'], job['source_far']) > 0
            accepted, T, info = self.register(job['target'], job['target_far'], job['source'], job['source_far']) if enough else (False, None, {'error': 'no points'})
            now = rospy.get_time()
            info['register_s'] = round(now - started, 3)
            with self.lock:
                merged = self.stage.on_registered(job, accepted, T, now, info)
                records = self.stage.drain()
            if merged is not None:
                a, b, T = merged
                msg = TransformStamped()
                msg.header.stamp, msg.header.frame_id, msg.child_frame_id = rospy.Time.from_sec(now), a, b
                t, q = msg.transform.translation, msg.transform.rotation
                t.x, t.y, t.z = (float(v) for v in T[:3, 3])
                q.x, q.y, q.z, q.w = (float(v) for v in quaternion(T[:3, :3]))
                self.sent[(a, b)] = msg
                self.merge_pub.publish(msg)
                rospy.loginfo('muitare_merge: sub-maps of %s and %s merged' % (a, b))
            self.write(records)


if __name__ == '__main__':
    rospy.init_node('muitare_merge')
    Node()
    rospy.spin()
