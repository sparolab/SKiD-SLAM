#!/usr/bin/env python3
"""Planner replay, ROS 1 side (planner_replay.py): gbplanner_node of the sourced catkin workspace. Needs a roscore.

  drive_ros1.py <input dir> <out dir> [--every 50] [--seconds S] [--core N]
ROS 1's sampler has no seed option (the ROS 2 tree's GBPLANNER_SEED): a comparison needs a build with one.
"""
import argparse
import json
import os
import subprocess
import sys
import time

import numpy as np
import rospkg
import rospy
from geometry_msgs.msg import PoseStamped, TransformStamped
from grid_map_msgs.msg import GridMap
from nav_msgs.msg import Odometry
from planner_msgs.srv import (planner_go_to_waypoint, planner_go_to_waypointRequest, planner_set_global_bound,
                              planner_set_global_boundRequest, planner_srv, planner_srvRequest)
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Float32MultiArray, MultiArrayDimension, String
from std_srvs.srv import Empty
from voxblox_msgs.msg import Layer

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import planner_replay as pr  # noqa: E402


def stamp(t):
    return rospy.Time(t // pr.NS, t % pr.NS)


def row(p):
    return [p.position.x, p.position.y, p.position.z, p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w]


class Ros1Adapter(object):
    def __init__(self, core):
        rospy.set_param('/use_sim_time', True)
        rospy.init_node('planner_replay_driver', disable_signals=True)
        self.core, R = core, pr.R
        self.pub_clock = rospy.Publisher('/clock', Clock, queue_size=10)
        self.pub_odom = rospy.Publisher(R + 'gbplanner/odometry', Odometry, queue_size=100, tcp_nodelay=True)
        self.pub_tf = rospy.Publisher(R + 'gbplanner/sensor_transform', TransformStamped, queue_size=40, tcp_nodelay=True)
        self.pub_cloud = rospy.Publisher(R + 'sensor_scan', PointCloud2, queue_size=10, tcp_nodelay=True)
        self.pub_map = rospy.Publisher(R + 'gbplanner/elevation_map', GridMap, queue_size=1, tcp_nodelay=True)
        self.known, self.status, self.layer = [], [], None
        rospy.Subscriber(R + 'gbplanner/coop/known', PointCloud2, self.on_known, queue_size=50)
        rospy.Subscriber(R + 'gbplanner/coop/status', String, lambda m: self.status.append(m.data), queue_size=200)
        self.srv = {k: rospy.ServiceProxy(R + name, t, persistent=False) for k, t, name in (
            ('plan', planner_srv, 'gbplanner_ros'), ('bound', planner_set_global_bound, 'gbplanner/set_global_bound'),
            ('goto', planner_go_to_waypoint, 'gbplanner/go_to_waypoint'), ('map', Empty, 'gbplanner_node/publish_map'))}
        self.last = None

    def on_known(self, m):
        self.known.append(np.frombuffer(m.data, '<f4').reshape(-1, m.point_step // 4)[:, :4].copy())

    def start(self, params, remaps, out):
        for k, v in params.items():
            rospy.set_param(pr.R + 'gbplanner_node/' + k, v)
        rospy.set_param(pr.R + 'pathFollower/twoWayDrive', False)
        exe = subprocess.check_output(['catkin_find', '--libexec', 'gbplanner', 'gbplanner_node'], text=True).split()[0]
        argv = (['taskset', '-c', str(self.core)] if self.core is not None else []) + [
            exe, '__ns:=/' + pr.ROBOT, '__name:=gbplanner_node'] + ['%s:=%s' % x for x in remaps.items()]
        return subprocess.Popen(argv, stdout=out, stderr=subprocess.STDOUT)

    def ready(self):
        out = [p.name for p in (self.pub_odom, self.pub_tf, self.pub_cloud, self.pub_map) if not p.get_num_connections()]
        for k, s in self.srv.items():
            try:
                s.wait_for_service(0.01)
            except rospy.ROSException:
                out.append(k)
        return out

    def clock(self, t):
        self.pub_clock.publish(Clock(clock=stamp(t)))

    def elevation(self, t, centre, cells):
        n, m = cells.shape[0], GridMap()
        m.info.header.stamp, m.info.header.frame_id = stamp(t), pr.ROBOT + '/map'
        m.info.resolution, m.info.length_x, m.info.length_y = 0.4, 0.4 * n, 0.4 * n
        m.info.pose.position.x, m.info.pose.position.y = float(centre[0]), float(centre[1])
        m.info.pose.orientation.w = 1.0
        m.layers, m.basic_layers = ['elevation'], ['elevation']
        data = Float32MultiArray()
        data.layout.dim = [MultiArrayDimension('column_index', n, n * n), MultiArrayDimension('row_index', n, n)]
        data.data = cells.ravel().tolist()
        m.data = [data]
        self.pub_map.publish(m)
        time.sleep(0.01)

    def scan(self, t, body, sensor, pts):
        o = Odometry()
        o.header.stamp, o.header.frame_id, o.child_frame_id = stamp(t), pr.ROBOT + '/map', pr.ROBOT + '/base_link'
        pr.put(o.pose.pose, body)
        self.pub_odom.publish(o)
        T = TransformStamped()
        T.header.stamp, T.header.frame_id, T.child_frame_id = stamp(t), pr.ROBOT + '/map', pr.ROBOT + '/velodyne'
        v, q = T.transform.translation, T.transform.rotation
        v.x, v.y, v.z = sensor[:3]
        q.x, q.y, q.z, q.w = sensor[3:7]
        self.pub_tf.publish(T)
        time.sleep(0.01)                      # another connection: the pose has to be there before its cloud
        m = PointCloud2()
        m.header.stamp, m.header.frame_id = stamp(t), pr.ROBOT + '/velodyne'
        m.height, m.width, m.point_step, m.row_step, m.is_dense = 1, len(pts), 16, 16 * len(pts), True
        m.fields = [PointField(n, 4 * i, PointField.FLOAT32, 1) for i, n in enumerate(('x', 'y', 'z', 'intensity'))]
        m.data = np.ascontiguousarray(pts).tobytes()
        self.pub_cloud.publish(m)
        time.sleep(0.01)

    def barrier(self):
        for _ in range(2):
            self.last = self.srv['bound'](planner_set_global_boundRequest(get_current_bound=True))

    def plan(self):
        r = self.srv['plan'](planner_srvRequest(bound_mode=planner_srvRequest.kExtendedBound))
        time.sleep(0.1)
        return r.status, [row(p) for p in r.path]

    def map(self):
        rospy.Subscriber(pr.R + 'gbplanner_node/tsdf_map_out', Layer, lambda m: setattr(self, 'layer', m), queue_size=1)
        time.sleep(3)
        self.srv['map']()
        end = time.time() + 10
        while self.layer is None and time.time() < end:
            time.sleep(0.01)
        layer = self.layer
        idx = np.array([[b.x_index, b.y_index, b.z_index] for b in layer.blocks]).reshape(-1, 3)
        data = [np.asarray(b.data, dtype=np.uint32).reshape(-1, 3)[:, :2].copy().view('<f4') for b in layer.blocks]
        order = np.lexsort(idx.T[::-1])
        return idx[order], np.vstack([data[i] for i in order])

    def services(self):
        b = self.last.bound_ret
        w = PoseStamped()
        w.header.frame_id = pr.ROBOT + '/map'
        w.pose.orientation.w = 1.0
        return {'set_global_bound': [b.min_val.x, b.min_val.y, b.min_val.z, b.max_val.x, b.max_val.y, b.max_val.z],
                'go_to_waypoint (start)': len(self.srv['goto'](planner_go_to_waypointRequest(waypoint=w)).path)}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('input')
    ap.add_argument('out')
    ap.add_argument('--every', type=int, default=50)
    ap.add_argument('--seconds', type=float)
    ap.add_argument('--core', type=int)
    ap.add_argument('--frozen', action='store_true', help='the clock stands still while the node works')
    a = ap.parse_args()
    tree = os.path.join(rospkg.RosPack().get_path('gbplanner'), 'config', 'ugv', 'cute_smb', 'main_tree.xml')
    print(json.dumps(pr.run(Ros1Adapter(a.core), a.input, a.out, tree, a.every, a.seconds, frozen=a.frozen)))


if __name__ == '__main__':
    main()
