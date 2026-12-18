#!/usr/bin/env python3
"""ROS side of SKID_TBAI_RESTART_TF_GUARD (tf_guard_ros_check.sh starts the master and the publishers).

  listen SECONDS   a tf2 listener that prints once a second whether robot2/base_link -> robot2/velodyne resolves
  guard  SECONDS   the supervisor's TfGuardNode for robot2 (robot description /robot2/robot_description), checked
                   every second as the supervisor does
"""
import os
import sys

import rospy

sys.dont_write_bytecode = True
sys.path.insert(0, os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', 'scripts'))

if __name__ == '__main__':
    what, seconds = sys.argv[1], float(sys.argv[2])
    rospy.init_node('tf_guard_check_' + what, anonymous=True)
    if what == 'listen':
        import tf2_ros
        buf = tf2_ros.Buffer()
        tf2_ros.TransformListener(buf)
        for i in range(int(seconds)):
            rospy.sleep(1.0)
            print('listener t=%d resolves=%d' % (i, buf.can_transform('robot2/base_link', 'robot2/velodyne',
                                                                       rospy.Time(0))), flush=True)
    else:
        import tbai_supervisor as sup
        g = sup.TfGuardNode('robot2', rospy.get_param('/robot2/robot_description'))
        end = rospy.get_time() + seconds
        while rospy.get_time() < end and not rospy.is_shutdown():
            rospy.sleep(1.0)
            if g.check('check'):
                print('guard acted (%d)' % g.acted, flush=True)
