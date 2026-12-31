#!/usr/bin/env python3
"""What the environment gives every planner, in the form TARE takes it (one node per robot that TARE plans).

Fence (~fence true; SKID_SCENE_FENCE=on): the scene's keep-in polygon in the robot's own frame, as TARE's viewpoint
  boundary (no viewpoint outside it). The polygon and the pose the simulator spawned the robot at are read from the
  parameters of this robot's scene_fence node (keep_in, spawn_x, spawn_y, spawn_yaw: the scene's launch file sets
  them), turned into the own frame as scene_fence.py does. Published on ~viewpoint_boundary every 5 s; TARE keeps
  the last one. A scene with keep_out areas is refused: they are not connected to TARE.
Crop (~scan_transform true; the environment's teammate crop): TARE's scan is already in the robot's own frame, and
  teammate_crop.py wants the pose of each cloud beside it: the identity, with the cloud's stamp, on ~transform.
Nothing of a teammate and nothing of the simulator's state is read.
"""
import math

import rospy
from geometry_msgs.msg import Point32, PolygonStamped, TransformStamped
from sensor_msgs.msg import PointCloud2


def world_to_own(point, spawn):
    dx, dy = point[0] - spawn[0], point[1] - spawn[1]
    c, s = math.cos(spawn[2]), math.sin(spawn[2])
    return (c * dx + s * dy, -s * dx + c * dy)


def boundary(keep_in, spawn, frame, stamp):
    msg = PolygonStamped()
    msg.header.frame_id = frame
    msg.header.stamp = stamp
    msg.polygon.points = [Point32(x=x, y=y, z=0.0) for x, y in (world_to_own(p, spawn) for p in keep_in)]
    return msg


def identity(header):
    msg = TransformStamped()
    msg.header = header
    msg.child_frame_id = header.frame_id
    msg.transform.rotation.w = 1.0
    return msg


def main():
    rospy.init_node('tare_inputs')
    frame = rospy.get_param('~frame')
    if rospy.get_param('~scan_transform', False):
        pub_t = rospy.Publisher('~transform', TransformStamped, queue_size=20)
        rospy.Subscriber('~cloud', PointCloud2, lambda m: pub_t.publish(identity(m.header)), queue_size=20)
    if not rospy.get_param('~fence', False):
        rospy.spin()
        return
    source = rospy.get_param('~fence_parameters', 'scene_fence')
    # roslaunch sets every parameter before it starts a node: a scene_fence without them is not there
    if not rospy.has_param(source + '/spawn_yaw'):
        rospy.logfatal('tare_inputs: the run has a scene fence for this robot, but there is no scene_fence node with its polygon and '
                       'start pose under %s: stopped, not run without the border', rospy.resolve_name(source))
        raise SystemExit(2)
    if rospy.get_param(source + '/keep_out', []):
        rospy.logfatal('tare_inputs: the scene fence has keep_out areas, which are not connected to TARE')
        raise SystemExit(2)
    keep_in = [(float(x), float(y)) for x, y in rospy.get_param(source + '/keep_in')]
    spawn = tuple(float(rospy.get_param(source + '/' + k)) for k in ('spawn_x', 'spawn_y', 'spawn_yaw'))
    pub = rospy.Publisher('~viewpoint_boundary', PolygonStamped, queue_size=1, latch=True)
    rospy.loginfo('tare_inputs: the scene polygon (%d corners) is TARE\'s viewpoint boundary in %s', len(keep_in), frame)
    every = rospy.Rate(0.2)
    while not rospy.is_shutdown():
        pub.publish(boundary(keep_in, spawn, frame, rospy.Time.now()))
        every.sleep()


if __name__ == '__main__':
    main()
