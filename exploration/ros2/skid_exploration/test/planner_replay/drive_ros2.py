#!/usr/bin/env python3
"""Planner replay, ROS 2 side (planner_replay.py): gbplanner_node of the sourced workspace (setup_planner_ros2.sh).

  GBPLANNER_SEED=1 drive_ros2.py <input dir> <out dir> [--every 50] [--seconds S] [--core N]
--core pins the node to one core. Two runs with the same seed still differ slightly in the map (README.md).
"""
import argparse
import array
import json
import os
import subprocess
import sys
import tempfile

import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from builtin_interfaces.msg import Time
from geometry_msgs.msg import Pose, PoseStamped, TransformStamped
from grid_map_msgs.msg import GridMap
from nav_msgs.msg import Odometry
from planner_msgs.srv import PlannerGoToWaypoint, PlannerSetGlobalBound, PlannerSrv
from rclpy.qos import QoSProfile
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Float32MultiArray, MultiArrayDimension, String
from std_srvs.srv import Empty
from voxblox_msgs.msg import Layer

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import planner_replay as pr  # noqa: E402


def stamp(t):
    return Time(sec=int(t // pr.NS), nanosec=int(t % pr.NS))


def row(p):
    return [p.position.x, p.position.y, p.position.z, p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w]


class Ros2Adapter(object):
    def __init__(self, core):
        rclpy.init()
        self.core = core
        self.node = rclpy.create_node('planner_replay_driver')
        n, R = self.node, pr.R
        self.pub_clock = n.create_publisher(Clock, '/clock', 10)
        self.pub_odom = n.create_publisher(Odometry, R + 'gbplanner/odometry', 100)
        self.pub_tf = n.create_publisher(TransformStamped, R + 'gbplanner/sensor_transform', 40)
        self.pub_cloud = n.create_publisher(PointCloud2, R + 'sensor_scan', 10)
        self.pub_map = n.create_publisher(GridMap, R + 'gbplanner/elevation_map', 1)
        self.known, self.status, self.layer = [], [], None
        n.create_subscription(PointCloud2, R + 'gbplanner/coop/known', self.on_known, 50)
        n.create_subscription(String, R + 'gbplanner/coop/status', lambda m: self.status.append(m.data), 200)
        self.srv = {k: n.create_client(t, R + name) for k, t, name in (
            ('plan', PlannerSrv, 'gbplanner_ros'), ('bound', PlannerSetGlobalBound, 'gbplanner/set_global_bound'),
            ('goto', PlannerGoToWaypoint, 'gbplanner/go_to_waypoint'), ('map', Empty, 'gbplanner_node/publish_map'))}
        self.last = None

    def on_known(self, m):
        self.known.append(np.frombuffer(bytes(m.data), '<f4').reshape(-1, m.point_step // 4)[:, :4].copy())

    def start(self, params, remaps, out):
        tree = {}
        for k, v in dict(params, **{'pathFollower/twoWayDrive': False}).items():
            if v == []:                                  # an empty list has no type in ROS 2: the parameter stays unset
                continue
            d = tree
            for part in k.split('/')[:-1]:
                d = d.setdefault(part, {})
            d[k.split('/')[-1]] = v
        f = tempfile.NamedTemporaryFile('w', suffix='.yaml', delete=False)
        yaml.safe_dump({'/**': {'ros__parameters': dict(tree, use_sim_time=True)}}, f)
        f.close()
        argv = ['taskset', '-c', str(self.core)] if self.core is not None else []
        argv += [os.path.join(get_package_prefix('gbplanner'), 'lib', 'gbplanner', 'gbplanner_node'), '--ros-args', '-r',
                 '__ns:=/' + pr.ROBOT, '--params-file', f.name]
        for a, b in remaps.items():
            argv += ['-r', a + ':=' + b]
        return subprocess.Popen(argv, stdout=out, stderr=subprocess.STDOUT)

    def ready(self):
        self.spin(0.0)
        return [k for k, c in self.srv.items() if not c.service_is_ready()] + [
            p.topic_name for p in (self.pub_odom, self.pub_tf, self.pub_cloud, self.pub_map) if not p.get_subscription_count()]

    def spin(self, seconds):
        rclpy.spin_once(self.node, timeout_sec=seconds)

    def clock(self, t):
        self.pub_clock.publish(Clock(clock=stamp(t)))

    def elevation(self, t, centre, cells):
        n, m = cells.shape[0], GridMap()
        m.header.stamp, m.header.frame_id = stamp(t), pr.ROBOT + '/map'
        m.info.resolution, m.info.length_x, m.info.length_y = 0.4, 0.4 * n, 0.4 * n
        m.info.pose.position.x, m.info.pose.position.y = float(centre[0]), float(centre[1])
        m.info.pose.orientation.w = 1.0
        m.layers, m.basic_layers = ['elevation'], ['elevation']
        data = Float32MultiArray()
        data.layout.dim = [MultiArrayDimension(label='column_index', size=n, stride=n * n),
                           MultiArrayDimension(label='row_index', size=n, stride=n)]
        data.data = cells.ravel().tolist()
        m.data = [data]
        self.pub_map.publish(m)
        self.pub_map.wait_for_all_acked(rclpy.duration.Duration(seconds=5))

    def scan(self, t, body, sensor, pts):
        o = Odometry()
        o.header.stamp, o.header.frame_id, o.child_frame_id = stamp(t), pr.ROBOT + '/map', pr.ROBOT + '/base_link'
        pr.put(o.pose.pose, body)
        self.pub_odom.publish(o)
        T = TransformStamped()
        T.header.stamp, T.header.frame_id, T.child_frame_id = stamp(t), pr.ROBOT + '/map', pr.ROBOT + '/velodyne'
        v, q = T.transform.translation, T.transform.rotation
        v.x, v.y, v.z = (float(x) for x in sensor[:3])
        q.x, q.y, q.z, q.w = (float(x) for x in sensor[3:7])
        self.pub_tf.publish(T)
        self.pub_tf.wait_for_all_acked(rclpy.duration.Duration(seconds=5))   # the pose is there before its cloud
        m = PointCloud2()
        m.header.stamp, m.header.frame_id = stamp(t), pr.ROBOT + '/velodyne'
        m.height, m.width, m.point_step, m.row_step, m.is_dense = 1, len(pts), 16, 16 * len(pts), True
        m.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                    for i, n in enumerate(('x', 'y', 'z', 'intensity'))]
        m.data = array.array('B', np.ascontiguousarray(pts).tobytes())
        self.pub_cloud.publish(m)
        self.pub_cloud.wait_for_all_acked(rclpy.duration.Duration(seconds=5))

    def call(self, name, request):
        f = self.srv[name].call_async(request)
        rclpy.spin_until_future_complete(self.node, f, timeout_sec=300)
        if f.result() is None:
            raise RuntimeError('no answer from the service %s' % name)
        return f.result()

    def barrier(self):
        self.last = self.call('bound', PlannerSetGlobalBound.Request(get_current_bound=True))
        self.last = self.call('bound', PlannerSetGlobalBound.Request(get_current_bound=True))

    def plan(self):
        r = self.call('plan', PlannerSrv.Request(bound_mode=PlannerSrv.Request.K_EXTENDED_BOUND, root_pose=Pose()))
        for _ in range(50):
            self.spin(0.002)
        return r.status, [row(p) for p in r.path]

    def map(self):
        self.node.create_subscription(Layer, pr.R + 'gbplanner_node/tsdf_map_out', lambda m: setattr(self, 'layer', m),
                                      QoSProfile(depth=1))
        for _ in range(300):
            self.spin(0.01)
        self.call('map', Empty.Request())
        for _ in range(1000):
            if self.layer is not None:
                break
            self.spin(0.01)
        return layer_arrays(self.layer)

    def services(self):
        b = self.last.bound_ret
        w = PoseStamped()
        w.header.frame_id = pr.ROBOT + '/map'
        w.pose.orientation.w = 1.0
        return {'set_global_bound': [b.min_val.x, b.min_val.y, b.min_val.z, b.max_val.x, b.max_val.y, b.max_val.z],
                'go_to_waypoint (start)': len(self.call('goto', PlannerGoToWaypoint.Request(waypoint=w)).path)}


def layer_arrays(layer):
    """Block indices sorted, and distance / weight of their voxels."""
    if layer is None:
        return np.zeros((0, 3), int), np.zeros((0, 2))
    idx = np.array([[b.x_index, b.y_index, b.z_index] for b in layer.blocks]).reshape(-1, 3)
    data = [np.asarray(b.data, dtype=np.uint32).reshape(-1, 3)[:, :2].copy().view('<f4') for b in layer.blocks]
    order = np.lexsort(idx.T[::-1])
    return idx[order], np.vstack([data[i] for i in order]) if data else np.zeros((0, 2))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('input')
    ap.add_argument('out')
    ap.add_argument('--every', type=int, default=50)
    ap.add_argument('--seconds', type=float)
    ap.add_argument('--core', type=int)
    ap.add_argument('--frozen', action='store_true', help='the clock stands still while the node works')
    a = ap.parse_args()
    tree = os.path.join(get_package_share_directory('gbplanner'), 'config', 'ugv', 'cute_smb', 'main_tree.xml')
    print(json.dumps(pr.run(Ros2Adapter(a.core), a.input, a.out, tree, a.every, a.seconds, frozen=a.frozen)))


if __name__ == '__main__':
    main()
