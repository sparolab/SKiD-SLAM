#!/usr/bin/env python3
"""Publish Gazebo-GT-derived LiDAR odometry in the camera_init interface of the LIO backends.

For each scan the latest Gazebo ModelStates pose and twist are expressed at
the sensor and relative to the first LiDAR pose. ModelStates has no source
timestamp, so the scan stamp identifies the trigger, not an exactly matched
GT sample. The initial gravity vector is derived from that same GT frame.
"""
import threading

import numpy as np
import rospy
from gazebo_msgs.msg import ModelStates
from geometry_msgs.msg import Vector3Stamped
from nav_msgs.msg import Odometry
from scipy.spatial.transform import Rotation as Rot
from sensor_msgs.msg import PointCloud2


_mat = (lambda r: r.as_matrix()) if hasattr(Rot, "as_matrix") else (lambda r: r.as_dcm())
_from_mat = Rot.from_matrix if hasattr(Rot, "from_matrix") else Rot.from_dcm
rospy.init_node("gt_odom_bridge")
model = rospy.get_param("~model_name")
sensor_offset = np.array([rospy.get_param("~lidar_x_offset", 0.0),
                          rospy.get_param("~lidar_y_offset", 0.0),
                          rospy.get_param("~lidar_z_offset", 0.4877)], dtype=float)
maximum_age = float(rospy.get_param("~maximum_model_state_age_s", 0.5))
if not np.all(np.isfinite(sensor_offset)) or not np.isfinite(maximum_age) or maximum_age <= 0:
    raise ValueError("Invalid model-to-LiDAR mount or GT receipt age")
pub = rospy.Publisher(rospy.get_param("~odometry_topic"), Odometry, queue_size=20)
gravity_pub = rospy.Publisher(rospy.get_param("~gravity_topic", "/" + model + "/fastlio/gravity"),
                              Vector3Stamped, queue_size=20)
lock = threading.Lock()
latest = [None]
origin = [None]


def on_states(message):
    value = None
    if model in message.name:
        i = message.name.index(model)
        if i < len(message.pose) and i < len(message.twist):
            pose, twist = message.pose[i], message.twist[i]
            p = np.array([pose.position.x, pose.position.y, pose.position.z])
            q = np.array([pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w])
            v = np.array([twist.linear.x, twist.linear.y, twist.linear.z])
            w = np.array([twist.angular.x, twist.angular.y, twist.angular.z])
            if (np.all(np.isfinite(np.concatenate((p, q, v, w)))) and
                    abs(np.linalg.norm(q) - 1.0) < 0.01):
                value = (p, _mat(Rot.from_quat(q)), v, w, rospy.Time.now())
    with lock:
        latest[0] = value


def on_scan(scan):
    with lock:
        state = latest[0]
    if state is None or scan.header.stamp.is_zero():
        return
    p, rotation, v, w, received = state
    age = (rospy.Time.now() - received).to_sec()
    if age < 0 or age > maximum_age:
        rospy.logwarn_throttle(2.0, "gt_odom_bridge %s: stale or reset Gazebo model state", model)
        return
    sensor_world_offset = rotation @ sensor_offset
    sensor = p + sensor_world_offset
    if origin[0] is None:
        origin[0] = (sensor, rotation)
        rospy.loginfo("gt_odom_bridge %s origin at %s", model, np.round(sensor, 3))
    initial_position, initial_rotation = origin[0]
    relative_position = initial_rotation.T @ (sensor - initial_position)
    relative_rotation = initial_rotation.T @ rotation
    q = _from_mat(relative_rotation).as_quat()
    # Gazebo ModelStates twist is in world axes; ROS odometry twist is in the
    # child (sensor/body) axes, including the rotating sensor lever arm.
    sensor_velocity = rotation.T @ (v + np.cross(w, sensor_world_offset))
    angular_velocity = rotation.T @ w
    odometry = Odometry()
    odometry.header.stamp = scan.header.stamp
    odometry.header.frame_id = "camera_init"
    odometry.child_frame_id = "body"
    odometry.pose.pose.position.x, odometry.pose.pose.position.y, odometry.pose.pose.position.z = relative_position
    (odometry.pose.pose.orientation.x, odometry.pose.pose.orientation.y,
     odometry.pose.pose.orientation.z, odometry.pose.pose.orientation.w) = q
    (odometry.twist.twist.linear.x, odometry.twist.twist.linear.y,
     odometry.twist.twist.linear.z) = sensor_velocity
    (odometry.twist.twist.angular.x, odometry.twist.twist.angular.y,
     odometry.twist.twist.angular.z) = angular_velocity
    gravity = Vector3Stamped()
    gravity.header = odometry.header
    gravity.vector.x, gravity.vector.y, gravity.vector.z = initial_rotation.T @ np.array([0., 0., -9.81])
    pub.publish(odometry)
    gravity_pub.publish(gravity)


rospy.Subscriber("/gazebo/model_states", ModelStates, on_states, queue_size=1)
rospy.Subscriber(rospy.get_param("~cloud_topic"), PointCloud2, on_scan, queue_size=5)
rospy.spin()
