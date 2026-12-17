#!/usr/bin/env python3
"""Synthetic publishers for the skid_rerun smoke run (run_smoke.sh): three robots driving circles, map updates, merge states
(robot1 aligns robot2 at 8 s, robot3 at 12 s, re-optimises at 20 s), GBPlanner markers and planned paths."""
import math
import struct
import time

import rospy
from geometry_msgs.msg import Point, PoseStamped, Transform
from nav_msgs.msg import Odometry, Path
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import PointCloud2, PointField
from skid_msgs.msg import CommergeMapMergeState, CommergeMapUpdate
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray

ROBOTS = ['robot1', 'robot2', 'robot3']
URDF = '''<robot name="box"><link name="base_link"><visual><geometry><box size="0.8 0.5 0.4"/></geometry></visual></link>
<link name="wheel"><visual><geometry><cylinder radius="0.15" length="0.1"/></geometry></visual></link>
<joint name="w" type="continuous"><parent link="base_link"/><child link="wheel"/><origin xyz="0.3 0.3 -0.1" rpy="1.57 0 0"/></joint>
</robot>'''


def cloud(frame, pts, stamp):
    m = PointCloud2()
    m.header.frame_id, m.header.stamp = frame, stamp
    m.height, m.width = 1, len(pts)
    m.fields = [PointField(n, 4 * i, PointField.FLOAT32, 1) for i, n in enumerate('xyz')]
    m.point_step, m.row_step, m.is_dense = 12, 12 * len(pts), True
    m.data = b''.join(struct.pack('<fff', *p) for p in pts)
    return m


def tf(x, y, yaw):
    t = Transform()
    t.translation.x, t.translation.y = x, y
    t.rotation.z, t.rotation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return t


def mk(ns, typ, pts, frame, color=(0.2, 0.8, 1.0), scale=0.1, text=''):
    m = Marker()
    m.header.frame_id, m.ns, m.type, m.action = frame, ns, typ, Marker.ADD
    m.pose.orientation.w = 1.0
    m.scale.x = m.scale.y = m.scale.z = scale
    m.color = ColorRGBA(color[0], color[1], color[2], 1.0)
    m.points = [Point(*p) for p in pts]
    m.text = text
    return m


def main():
    rospy.init_node('synth_pub')
    clock = rospy.Publisher('/clock', Clock, queue_size=1)
    pubs = {}
    for r in ROBOTS:
        rospy.set_param('/%s/robot_description' % r, URDF)
        pubs[r] = dict(
            odom=rospy.Publisher('/%s/state_estimation' % r, Odometry, queue_size=5),
            map=rospy.Publisher('/%s/official_keyframe_adapter/unused/map_updates' % r, CommergeMapUpdate,
                                queue_size=5),
            state=rospy.Publisher('/%s/skid/map_merge/state' % r, CommergeMapMergeState, queue_size=5, latch=True),
            graph=rospy.Publisher('/%s/vis/planning_graph' % r, MarkerArray, queue_size=1),
            gg=rospy.Publisher('/%s/vis/planning_global_graph' % r, MarkerArray, queue_size=1),
            best=rospy.Publisher('/%s/vis/best_planning_paths' % r, MarkerArray, queue_size=1),
            path=rospy.Publisher('/%s/gbplanner/planned_path' % r, Path, queue_size=1))
    time.sleep(2.0)
    t, step, dt = 0.0, 0, 0.05
    wall_end = rospy.get_param('~duration', 30.0)
    while t < wall_end and not rospy.is_shutdown():
        t += dt
        step += 1
        now = rospy.Time.from_sec(t)
        clock.publish(Clock(clock=now))
        for i, r in enumerate(ROBOTS):
            frame = r + '/map'
            a = 0.2 * t + i
            x, y = 6 * math.cos(a), 6 * math.sin(a)
            o = Odometry()
            o.header.frame_id, o.header.stamp, o.child_frame_id = frame, now, r + '/base_link'
            o.pose.pose.position.x, o.pose.pose.position.y = x, y
            o.pose.pose.orientation.z, o.pose.pose.orientation.w = math.sin((a + math.pi / 2) / 2), math.cos((a + math.pi / 2) / 2)
            pubs[r]['odom'].publish(o)
            if step % 20 == 0:
                pts = [(x + 2 * math.cos(k * 0.3), y + 2 * math.sin(k * 0.3), 0.2 * (k % 5)) for k in range(40)]
                u = CommergeMapUpdate()
                u.header.stamp, u.header.frame_id, u.robot_id = now, frame, r
                u.cloud = cloud(frame, pts, now)
                u.point_count = len(pts)
                pubs[r]['map'].publish(u)
                ga = MarkerArray(markers=[
                    mk('edges', Marker.LINE_LIST, [(x, y, 0), (x + 1, y, 0), (x, y, 0), (x, y + 1, 0)], frame),
                    mk('vertices', Marker.SPHERE_LIST, [(x + 1, y, 0), (x, y + 1, 0)], frame, scale=0.3)])
                pubs[r]['graph'].publish(ga)
                gg = MarkerArray(markers=[
                    mk('edges', Marker.LINE_LIST, [(0, 0, 0), (x, y, 0)], frame, (1, 1, 0)),
                    mk('frontier', Marker.SPHERE_LIST, [(x + 3, y, 0), (x, y + 3, 0)], frame, (1, 0, 0), 0.7),
                    mk('gain', Marker.TEXT_VIEW_FACING, [], frame, text='12.0')])
                pubs[r]['gg'].publish(gg)
                if t > 25 and r == 'robot1':
                    clear = Marker()
                    clear.action = Marker.DELETEALL
                    pubs[r]['best'].publish(MarkerArray(markers=[clear]))
                else:
                    pubs[r]['best'].publish(MarkerArray(markers=[
                        mk('best_path', Marker.LINE_STRIP, [(x, y, 0), (x + 2, y + 1, 0), (x + 4, y + 1, 0)], frame)]))
                p = Path()
                p.header.frame_id, p.header.stamp = frame, now
                for k in range(5):
                    ps = PoseStamped()
                    ps.pose.position.x, ps.pose.position.y = x + k, y + 0.5 * k
                    ps.pose.orientation.w = 1.0
                    p.poses.append(ps)
                pubs[r]['path'].publish(p)
        # merge states
        if step == int(8 / dt) or step == int(12 / dt) or step == int(20 / dt):
            s = CommergeMapMergeState()
            s.header.stamp, s.anchor_robot = now, 'robot1'
            s.aligned_robots = ['robot1', 'robot2'] + (['robot3'] if t >= 12 else [])
            shift = 3.0 if t >= 20 else 0.0
            s.transforms_common_from_local = [tf(0, 0, 0), tf(20 + shift, 5, 0.4)] + ([tf(-15, 10, -0.8)] if t >= 12 else [])
            s.all_configured_robots_aligned = t >= 12
            s.rejected_alignment_count = 1 if t >= 20 else 0
            pubs['robot1']['state'].publish(s)
            s2 = CommergeMapMergeState()
            s2.header.stamp, s2.anchor_robot = now, 'robot2'
            s2.aligned_robots = ['robot1']
            s2.transforms_common_from_local = [tf(-20, -5, -0.4)]
            pubs['robot2']['state'].publish(s2)
        time.sleep(dt / 2)  # sim runs ~2x real time


if __name__ == '__main__':
    main()
