#!/usr/bin/env python3
"""Pure-pursuit follower: GBPlanner/PCI trajectory -> /cmd_vel for the MarsLab rover.
At the end of a path the rover turns in place to the path's final heading (GBPlanner
picks viewpoints with a heading; the rear 140 deg of the LiDAR is blind)."""
import math, rospy
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from trajectory_msgs.msg import MultiDOFJointTrajectory
rospy.init_node('marslab_follower')
V, W, LA, TURN = [rospy.get_param('~' + k, d) for k, d in (('v', 1.2), ('w', 0.5), ('lookahead', 2.5), ('turn_in_place_rad', 1.0))]
def yaw_of(q): return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
def wrap(a): return math.atan2(math.sin(a), math.cos(a))
path, goal_yaw, pose = [], None, None
def on_traj(m):
    global path, goal_yaw
    pts = [p.transforms[0] for p in m.points if p.transforms]
    path = [(t.translation.x, t.translation.y) for t in pts]
    goal_yaw = yaw_of(pts[-1].rotation) if pts else None
def on_odom(m):
    global pose
    pose = (m.pose.pose.position.x, m.pose.pose.position.y, yaw_of(m.pose.pose.orientation))
rospy.Subscriber('trajectory', MultiDOFJointTrajectory, on_traj, queue_size=1)
rospy.Subscriber('/gt_odom', Odometry, on_odom, queue_size=1)
pub = rospy.Publisher('/cmd_vel', Twist, queue_size=1)
r = rospy.Rate(10)
while not rospy.is_shutdown():
    c = Twist()
    if pose and path:
        x, y, th = pose
        while len(path) > 1 and math.hypot(path[0][0] - x, path[0][1] - y) < LA: path.pop(0)
        gx, gy = path[0]
        if len(path) == 1 and math.hypot(gx - x, gy - y) < 0.4: path = []
        else:
            e = wrap(math.atan2(gy - y, gx - x) - th)
            c.angular.z = max(-W, min(W, 1.2 * e))
            c.linear.x = 0.0 if abs(e) > TURN else V * max(0.3, math.cos(e))
    elif pose and goal_yaw is not None:
        e = wrap(goal_yaw - pose[2])
        if abs(e) < 0.15: goal_yaw = None
        else: c.angular.z = max(-W, min(W, 1.5 * e))
    pub.publish(c); r.sleep()
