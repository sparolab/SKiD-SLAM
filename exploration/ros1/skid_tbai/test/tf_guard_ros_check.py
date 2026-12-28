#!/usr/bin/env python3
"""ROS side of SKID_TBAI_RESTART_TF_GUARD (tf_guard_ros_check.sh starts the master and the publishers).

  listen SECONDS   a tf2 listener that prints once a second whether robot2/base_link -> robot2/velodyne resolves
  guard  SECONDS   the supervisor's TfGuardNode for robot2 (robot description /robot2/robot_description), checked
                   every second as the supervisor does
  parents          a new /tf_static subscriber collects every publisher's latched message for 2 s and prints each
                   robot2/ frame with more than one parent; exit 1 if there is one (or no robot2 frame at all)
  tbai_urdf FILE   prints the URDF tbai gets with the switch on (tbai_supervisor.tbai_urdf)
"""
import os
import sys

sys.dont_write_bytecode = True
sys.path.insert(0, os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', 'scripts'))

if __name__ == '__main__':
    what = sys.argv[1]
    if what == 'tbai_urdf':
        import tbai_supervisor as sup
        sys.stdout.write(sup.tbai_urdf(open(sys.argv[2]).read()))
        sys.exit(0)
    import rospy
    rospy.init_node('tf_guard_check_' + what, anonymous=True)
    if what == 'listen':
        import tf2_ros
        buf = tf2_ros.Buffer()
        tf2_ros.TransformListener(buf)
        for i in range(int(float(sys.argv[2]))):
            rospy.sleep(1.0)
            print('listener t=%d resolves=%d' % (i, buf.can_transform('robot2/base_link', 'robot2/velodyne',
                                                                       rospy.Time(0))), flush=True)
    elif what == 'parents':
        from tf2_msgs.msg import TFMessage
        parents = {}

        def on(msg):
            for t in msg.transforms:
                parents.setdefault(t.child_frame_id.lstrip('/'), set()).add(t.header.frame_id.lstrip('/'))
        rospy.Subscriber('/tf_static', TFMessage, on, queue_size=50)
        rospy.sleep(2.0)
        own = {c: p for c, p in parents.items() if c.startswith('robot2/')}
        bad = {c: sorted(p) for c, p in own.items() if len(p) != 1}
        print('tf_static: %d robot2 frames, %d with more than one parent %s' % (len(own), len(bad), bad), flush=True)
        sys.exit(1 if bad or not own else 0)
    else:
        import tbai_supervisor as sup
        g = sup.TfGuardNode('robot2', rospy.get_param('/robot2/robot_description'))
        end = rospy.get_time() + float(sys.argv[2])
        while rospy.get_time() < end and not rospy.is_shutdown():
            rospy.sleep(1.0)
            if g.check('check'):
                print('guard acted (%d)' % g.acted, flush=True)
