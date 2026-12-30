#!/usr/bin/env python3
"""Teammate transforms for one robot's MGGPlanner (SKID_MGG_FRAMES=gt|merge).

MGGPlanner places a teammate's graph with T_self_from_mate (rrg.cpp, PlanningParams/teammate_frames=transforms,
MGGPlanner.patch). This node publishes them for its robot:
  Out  /<robot>/mgg/teammate_transforms  tf2_msgs/TFMessage, every 1/rate_hz s: one TransformStamped per teammate
       with a known transform, header.frame_id <robot>/map, child_frame_id <mate>/map, the transform = the pose of the
       teammate's frame in this robot's frame (p_self = R p_mate + t). A teammate missing from it is absent: MGGPlanner
       drops its graph.
  source=gt: the relative poses of the start from the simulator. The node estimates
       T_world_from_<robot>/map once, from Gazebo's model pose (with the sensor mount) and /<robot>/state_estimation
       while the robot stands (mgg_frames.WorldFromMap), publishes it latched on /<robot>/mgg/world_from_map
       (geometry_msgs/TransformStamped) and reads the teammates' from theirs. It is fitted once: the drift of an
       odometry after the start is not in it.
  source=merge: this robot's own merge state, ~merge_state_topic (default
       /<robot>/skid/map_merge/state, skid_msgs/CommergeMapMergeState of the robot's skid_merge: the robot itself
       with the identity and each teammate it has aligned, as T_self_from_mate). A teammate appears once this robot
       has aligned it, and its transform follows the robot's later estimates. Nothing of another robot is read.
Log: <log_dir>/<robot>_mgg_frames.jsonl, one line when a teammate's transform appears or changes.
"""
import json
import os
import sys
import threading

import numpy as np
import rospy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from tf2_msgs.msg import TFMessage

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import mgg_frames  # noqa: E402


def transform_msg(parent, child, T, stamp):
    m = TransformStamped()
    m.header.stamp, m.header.frame_id, m.child_frame_id = stamp, parent, child
    m.transform.translation.x, m.transform.translation.y, m.transform.translation.z = (float(v) for v in T[1])
    q = mgg_frames.quaternion_of(T[0])
    m.transform.rotation.x, m.transform.rotation.y, m.transform.rotation.z, m.transform.rotation.w = q
    return m


def transform_of(tr):
    r, t = tr.rotation, tr.translation
    return mgg_frames.rotation_of(r.x, r.y, r.z, r.w), np.array([t.x, t.y, t.z])


class FramesBridge:
    def __init__(self):
        self.robot = rospy.get_param('~robot')
        self.mates = [r for r in mgg_frames.robot_list(rospy.get_param('~teammates', '')) if r != self.robot]
        self.source = rospy.get_param('~source', 'gt')
        if self.source not in ('gt', 'merge'):
            raise ValueError('source must be gt or merge')
        self.lock = threading.Lock()
        self.common_from_local = {}  # robot -> (R, t)
        self.logged = {}
        self.log = None
        log_dir = rospy.get_param('~log_dir', '')
        if log_dir:
            os.makedirs(log_dir, exist_ok=True)
            self.log = open(os.path.join(log_dir, '%s_mgg_frames.jsonl' % self.robot), 'a', buffering=1)
        self.pub = rospy.Publisher('/%s/mgg/teammate_transforms' % self.robot, TFMessage, queue_size=2)
        if self.source == 'gt':
            from gazebo_msgs.msg import ModelStates
            mount = [float(rospy.get_param('~sensor_offset_x', 0.0)), 0.0, float(rospy.get_param('~sensor_offset_z', 0.0))]
            self.estimator = mgg_frames.WorldFromMap(mount, needed=int(rospy.get_param('~samples', 20)))
            self.start = mgg_frames.StartFrames()   # each robot's start frame once, never replaced
            self.model = None
            self.own_pub = rospy.Publisher('/%s/mgg/world_from_map' % self.robot, TransformStamped, queue_size=1,
                                           latch=True)
            self.models_sub = rospy.Subscriber('/gazebo/model_states', ModelStates, self.on_models, queue_size=1)
            self.odom_sub = rospy.Subscriber('/%s/state_estimation' % self.robot, Odometry, self.on_odom, queue_size=5)
            for mate in self.mates:
                rospy.Subscriber('/%s/mgg/world_from_map' % mate, TransformStamped, self.on_mate_world,
                                 callback_args=mate, queue_size=1)
        else:
            from skid_msgs.msg import CommergeMapMergeState
            topic = rospy.get_param('~merge_state_topic', '/%s/skid/map_merge/state' % self.robot)
            rospy.Subscriber(topic, CommergeMapMergeState, self.on_merge_state, queue_size=2)
        rospy.Timer(rospy.Duration(1.0 / float(rospy.get_param('~rate_hz', 1.0))), self.publish)

    # gt
    def on_models(self, msg):
        if self.robot in msg.name:
            p = msg.pose[msg.name.index(self.robot)]
            with self.lock:
                self.model = (mgg_frames.rotation_of(p.orientation.x, p.orientation.y, p.orientation.z,
                                                     p.orientation.w),
                              np.array([p.position.x, p.position.y, p.position.z]))

    def on_odom(self, msg):
        with self.lock:
            model = self.model
        if model is None:
            return
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        T = self.estimator.add(model[0], model[1], mgg_frames.rotation_of(q.x, q.y, q.z, q.w),
                               np.array([p.x, p.y, p.z]))
        if T is None:
            return
        self.models_sub.unregister()
        self.odom_sub.unregister()
        with self.lock:
            if not self.start.give(self.robot, T):
                return
            self.common_from_local[self.robot] = T
        self.own_pub.publish(transform_msg('world', self.robot + '/map', T, msg.header.stamp))
        rospy.loginfo('%s: <robot>/map in the world from ground truth: t=(%.2f, %.2f, %.2f)', self.robot, *T[1])
        self.write(event='world_from_map', t=[float(v) for v in T[1]],
                   q=[float(v) for v in mgg_frames.quaternion_of(T[0])])

    def on_mate_world(self, msg, mate):
        T = transform_of(msg.transform)
        with self.lock:
            if not self.start.give(mate, T):
                return
            self.common_from_local[mate] = T
        self.write(event='mate_world_from_map', mate=mate, t=[float(v) for v in T[1]],
                   q=[float(v) for v in mgg_frames.quaternion_of(T[0])])

    # merge
    def on_merge_state(self, msg):
        wanted = set(self.mates) | {self.robot}
        frames = {r: transform_of(T) for r, T in zip(msg.aligned_robots, msg.transforms_common_from_local)
                  if r in wanted}
        with self.lock:
            self.common_from_local = frames

    def publish(self, _event):
        with self.lock:
            mates = mgg_frames.teammate_transforms(self.robot, dict(self.common_from_local))
        stamp = rospy.Time.now()
        out = TFMessage()
        for mate in sorted(mates):
            T = mates[mate]
            out.transforms.append(transform_msg(self.robot + '/map', mate + '/map', T, stamp))
            last = self.logged.get(mate)
            if last is None or np.linalg.norm(last[1] - T[1]) > 0.05 or mgg_frames.angle_between(last[0], T[0]) > \
                    np.radians(0.5):
                self.logged[mate] = T
                self.write(event='teammate_transform', mate=mate, t=[float(v) for v in T[1]],
                           q=[float(v) for v in mgg_frames.quaternion_of(T[0])])
        self.pub.publish(out)

    def write(self, **fields):
        if self.log:
            fields.update(robot=self.robot, stamp=rospy.get_time(), source=self.source)
            self.log.write(json.dumps(fields) + '\n')


if __name__ == '__main__':
    rospy.init_node('mgg_frames_bridge')
    FramesBridge()
    rospy.spin()
