#!/usr/bin/env python3
"""Fixed planner inputs (ROS 1): odometry + TF at the saved pose and the saved elevation map."""
import sys, numpy as np, rospy, tf2_ros
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from grid_map_msgs.msg import GridMap
from std_msgs.msg import Float32MultiArray, MultiArrayDimension
d = np.load(sys.argv[1]); E, pos, quat = d['E'], d['pos'], d['quat']; n = E.shape[0]
rospy.init_node('plan_inputs')
po, pg = rospy.Publisher('/gt_odom', Odometry, queue_size=10), rospy.Publisher('/elevation_map', GridMap, queue_size=1)
tfb, stb = tf2_ros.TransformBroadcaster(), tf2_ros.StaticTransformBroadcaster()
st = TransformStamped(); st.header.frame_id, st.child_frame_id = 'Body_Chassis', 'lidar_link'
st.transform.translation.x, st.transform.translation.y, st.transform.translation.z = 0.45, 0.25, 2.2; st.transform.rotation.w = 1.0
stb.sendTransform(st)
r = rospy.Rate(10)
while not rospy.is_shutdown():
    now = rospy.Time.now()
    o = Odometry(); o.header.stamp, o.header.frame_id, o.child_frame_id = now, 'world', 'Body_Chassis'
    o.pose.pose.position.x, o.pose.pose.position.y, o.pose.pose.position.z = map(float, pos)
    o.pose.pose.orientation.x, o.pose.pose.orientation.y, o.pose.pose.orientation.z, o.pose.pose.orientation.w = map(float, quat)
    po.publish(o)
    t = TransformStamped(); t.header, t.child_frame_id = o.header, 'Body_Chassis'
    t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = map(float, pos)
    t.transform.rotation = o.pose.pose.orientation; tfb.sendTransform(t)
    g = GridMap(); g.info.header.stamp, g.info.header.frame_id = now, 'world'
    g.info.resolution, g.info.length_x, g.info.length_y = float(d['res']), float(n * d['res']), float(n * d['res'])
    g.info.pose.position.x, g.info.pose.position.y, g.info.pose.orientation.w = float(d['cx']), float(d['cy']), 1.0
    g.layers = g.basic_layers = ['elevation']
    a = Float32MultiArray(); a.layout.dim = [MultiArrayDimension(label='column_index', size=n, stride=n * n), MultiArrayDimension(label='row_index', size=n, stride=n)]
    a.data = E[::-1, ::-1].T.ravel().astype(np.float32).tolist(); g.data = [a]; pg.publish(g)
    r.sleep()
