#!/usr/bin/env python3
"""A robot's pose for its teammates' scan crop, in a run without our cooperative stage (SKID_BASELINE_MASK_TEAMMATES=on).

In a run of our own planners the pose a teammate crops its scan with (skid_coop teammate_crop.py) is the planner's own
announcement, gbplanner/coop/self, which coop_view sends over the link and turns into gbplanner/coop/mate. A baseline
run has neither that planner nor coop_view, so this node does those two steps and nothing else of the cooperative
stage: no known cells, no joined flags, no frames for a planner.

  own pose    ~pose (Odometry, the robot in its own map frame) -> every ~period_s (2 s, the planner's coop_period_s)
              /<robot>/skid/out/coop_self: position, and in twist.linear.x the speed, measured as the planner measures
              it (path / time once the robot has left its first cell and covered ~horizon_m; ~configured_speed before)
  teammates   /<robot>/skid/link/<mate>/coop_self, as the link relay delivers it, x this robot's own merge state
              (/<robot>/skid/map_merge/state) -> /<robot>/gbplanner/coop/mate (Odometry in the own frame). Nothing
              goes out before this robot's merge holds the teammate (skid_coop.coop_logic.CoopView, unchanged).

Params: ~robot (default: the namespace), ~mates (list or comma-separated), ~period_s (2.0), ~configured_speed (m/s),
        ~horizon_m (6.0), ~cell_m (0.8), ~log_dir ('' none), ~body_behind_m (0.0): ~pose is the LiDAR's and the body
        centre lies this far behind it (gbplanner/odometry, which the planner announces from, is the body centre)
Log (log_dir): teammate_pose_<robot>.jsonl: start, mate_joined, and every 10 s how many poses went out and came in.
"""
import json
import math
import os
import threading

import rospy
from nav_msgs.msg import Odometry

from skid_coop import coop_logic as C
from skid_msgs.msg import CommergeMapMergeState


class AchievedSpeed(object):
    """The speed GBPlanner 3 announces (coop_team::AchievedSpeed in patches/after_cute/gbplanner_ros.patch), without
    the hold at a meeting place, which a baseline run does not have."""

    def __init__(self, configured, horizon, cell):
        self.configured, self.horizon, self.cell = float(configured), float(horizon), float(cell)
        self.started = self.moved = False
        self.path = self.time = self.last_t = 0.0
        self.start = self.last = (0.0, 0.0, 0.0)

    def add(self, p, t):
        if not self.started or t < self.last_t:     # the first sample, or the clock was set back: start again
            self.started, self.moved = True, False
            self.path = self.time = 0.0
            self.start = p
        elif not self.moved:
            self.moved = math.dist(p, self.start) > self.cell   # counted from the next sample on
        else:
            self.path += math.dist(p, self.last)
            self.time += t - self.last_t
        self.last, self.last_t = p, t

    def measured(self):
        return self.path > 0 and self.path >= self.horizon and self.time > 0

    def value(self):
        return self.path / self.time if self.measured() else self.configured


class Node(object):
    def __init__(self):
        ns = rospy.get_namespace().strip('/')
        self.robot = rospy.get_param('~robot', ns)
        mates = rospy.get_param('~mates', [])
        if isinstance(mates, str):
            mates = [m.strip() for m in mates.split(',') if m.strip()]
        self.mates = [m for m in mates if m != self.robot]
        self.period = float(rospy.get_param('~period_s', 2.0))
        self.speed = AchievedSpeed(rospy.get_param('~configured_speed', 0.5), rospy.get_param('~horizon_m', 6.0),
                                   rospy.get_param('~cell_m', 0.8))
        self.behind = float(rospy.get_param('~body_behind_m', 0.0))
        self.view = C.CoopView(self.robot, self.mates, 'on', self.period)
        self.lock = threading.Lock()
        self.pose = None
        self.sent_at = None
        self.counts = dict(sent=0, heard={}, passed={})
        self.logged_at = None
        self.log = None
        log_dir = rospy.get_param('~log_dir', '')
        if log_dir:
            os.makedirs(log_dir, exist_ok=True)
            self.log = open(os.path.join(log_dir, 'teammate_pose_%s.jsonl' % self.robot), 'a')
        r = '/' + self.robot
        self.out_self = rospy.Publisher(r + '/skid/out/coop_self', Odometry, queue_size=20)
        self.pub_mate = rospy.Publisher(r + '/gbplanner/coop/mate', Odometry, queue_size=20)
        self.write({'event': 'start', 'robot': self.robot, 'mates': self.mates, 'period_s': self.period,
                    'body_behind_m': self.behind, 'configured_speed': self.speed.configured, 'horizon_m': self.speed.horizon, 'cell_m': self.speed.cell})
        rospy.Subscriber('~pose', Odometry, self.on_pose, queue_size=5)
        rospy.Subscriber(r + '/skid/map_merge/state', CommergeMapMergeState, self.on_merge, queue_size=2)
        for m in self.mates:
            rospy.Subscriber('%s/skid/link/%s/coop_self' % (r, m), Odometry, self.on_mate_self, m, queue_size=20)
        self.timer = rospy.Timer(rospy.Duration(0.5), self.tick)

    def write(self, d):
        if self.log:
            d.setdefault('stamp_s', round(rospy.get_time(), 3))
            self.log.write(json.dumps(d) + '\n')
            self.log.flush()

    def on_pose(self, msg):
        with self.lock:
            self.pose = msg
        self.announce()

    def announce(self):
        """The own pose, every period of simulated time (the planner announces at its own coop_period_s)."""
        with self.lock:
            msg = self.pose
            if msg is None:
                return
            t = msg.header.stamp.to_sec()
            if self.sent_at is not None and 0 <= t - self.sent_at < self.period:
                return
            self.sent_at = t
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            xyz = (p.x - self.behind * math.cos(yaw), p.y - self.behind * math.sin(yaw), p.z)
            self.speed.add(xyz, t)
            out = Odometry()
            out.header.stamp = msg.header.stamp
            out.header.frame_id = msg.header.frame_id
            out.pose.pose.position.x, out.pose.pose.position.y, out.pose.pose.position.z = xyz
            out.pose.pose.orientation.w = 1.0
            out.twist.twist.linear.x = self.speed.value()
            self.counts['sent'] += 1
        self.out_self.publish(out)

    def on_merge(self, msg):
        transforms = [C.matrix_of(T.rotation, T.translation) for T in msg.transforms_common_from_local]
        with self.lock:
            self.view.on_merge(list(msg.aligned_robots), transforms, list(msg.local_map_frames))

    def on_mate_self(self, msg, mate):
        p = msg.pose.pose.position
        with self.lock:
            self.counts['heard'][mate] = self.counts['heard'].get(mate, 0) + 1
            poses = [o for o in self.view.on_mate_self(mate, msg.header.frame_id, (p.x, p.y, p.z), msg.twist.twist.linear.x,
                                                       msg.header.stamp.to_sec()) if isinstance(o, C.MatePose)]
            self.counts['passed'][mate] = self.counts['passed'].get(mate, 0) + len(poses)
        for o in poses:      # as coop_view.py publishes it
            out = Odometry()
            out.header.stamp = rospy.Time.from_sec(o.stamp)
            out.header.frame_id = o.own_frame
            out.child_frame_id = o.mate_frame
            out.pose.pose.position.x, out.pose.pose.position.y, out.pose.pose.position.z = o.position
            out.pose.pose.orientation.w = 1.0
            out.twist.twist.linear.x = o.speed
            self.pub_mate.publish(out)

    def tick(self, _event):
        now = rospy.get_time()
        if now <= 0:
            return
        with self.lock:
            self.view.tick(now)      # the join: a teammate this robot's merge holds; its other outputs are not used
            events = [e for e in self.view.events if e.get('event') == 'mate_joined']
            del self.view.events[:]
            counts = None
            if self.logged_at is None:
                self.logged_at = now
            elif now - self.logged_at >= 10.0:
                self.logged_at = now
                counts, self.counts = self.counts, dict(sent=0, heard={}, passed={})
        for e in events:
            self.write({'event': 'mate_joined', 'robot': self.robot, 'mate': e['mate'], 'stamp_s': e['stamp_s']})
        if counts is not None:
            self.write(dict({'event': 'poses', 'robot': self.robot}, **counts))


if __name__ == '__main__':
    rospy.init_node('teammate_pose_link')
    Node()
    rospy.spin()
